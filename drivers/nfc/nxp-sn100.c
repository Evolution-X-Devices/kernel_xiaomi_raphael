// SPDX-License-Identifier: GPL-2.0-only
/*
 * NXP SN100 NFC controller, with the /dev/nq-nci interface of the 4.14 kernel.
 *
 * The NCI protocol is implemented by the Android NFC HAL. The embedded secure
 * element is powered by the same enable line, so its users share this device.
 *
 * Copyright (C) 2019-2021 NXP
 * Copyright (c) 2022-2024 Qualcomm Innovation Center, Inc. All rights reserved.
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/slab.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>

#define SN100_MAGIC		0xe9
#define SN100_SET_PWR		_IOW(SN100_MAGIC, 0x01, u32)
#define SN100_ESE_SET_PWR	_IOW(SN100_MAGIC, 0x02, u32)
#define SN100_ESE_GET_PWR	_IOR(SN100_MAGIC, 0x03, u32)
#define SN100_READ_PENDING	_IOW(SN100_MAGIC, 0x04, u32)
#define SN100_GET_GPIO_STATUS	_IOR(SN100_MAGIC, 0x05, u32)
#define SN100_ESE_COLD_RESET	_IOWR(SN100_MAGIC, 0x08, struct sn100_ese_arg)
#define SN100_GET_INFO		_IOW(SN100_MAGIC, 0x09, unsigned int)

#define SN100_HDR_LEN		3
#define SN100_READ_MAX		(SN100_HDR_LEN + 255)
#define SN100_WRITE_MAX		4100
#define SN100_GPIO_SETTLE_US	10000
#define SN100_RETRY_US		3000
#define SN100_WRITE_IRQ_POLLS	5
#define SN100_WRITE_RETRIES	3
#define SN100_WAKEUP_MS		100
#define SN100_RSP_MS		2000
#define SN100_ESE_RSP_MS	90

#define SN100_NCI_RSP		0x40
#define SN100_NCI_NTF		0x60
#define SN100_RESET_NTF_LEN	13
#define SN100_DL_VERSION_LEN	20

#define SN100_PROP_CMD		0x2f
#define SN100_PROP_RSP		0x4f
#define SN100_OID_COLD_RESET	0x1e
#define SN100_OID_PROTECT	0x1f
#define SN100_SRC_NONE		0xff

enum sn100_power {
	SN100_POWER_OFF,
	SN100_POWER_ON,
	SN100_DOWNLOAD_RESET,
	SN100_DOWNLOAD_HIGH = 4,
	SN100_HARD_RESET,
	SN100_DOWNLOAD_LOW,
	SN100_NFC_ENABLE,
	SN100_NFC_DISABLE,
};

enum sn100_ese_power {
	SN100_ESE_ON,
	SN100_ESE_OFF,
	SN100_ESE_STATE,
};

enum sn100_ese_cmd {
	SN100_ESE_RESET,
	SN100_ESE_PROTECT,
	SN100_ESE_UNPROTECT,
};

struct sn100_ese_arg {
	__u64 buf;
	__u32 buf_size;
	__u8 type;
};

struct sn100_ese_request {
	__u8 src;
	__u8 sub_cmd;
	__u16 reserved;
};

static_assert(sizeof(struct sn100_ese_arg) == 16);
static_assert(sizeof(struct sn100_ese_request) == 4);

struct sn100 {
	struct i2c_client *client;
	struct miscdevice misc;
	struct gpio_desc *irq_gpio;
	struct gpio_desc *enable;
	struct gpio_desc *download;
	struct gpio_desc *clkreq;

	struct mutex open_lock;		/* Protects users. */
	struct mutex read_lock;		/* Protects rx_buf. */
	struct mutex write_lock;	/* Protects tx_buf and the eSE commands. */
	unsigned int users;
	u8 *rx_buf;
	u8 *tx_buf;

	spinlock_t irq_lock;		/* Keeps the interrupt enable balanced. */
	wait_queue_head_t read_wait;
	bool irq_enabled;
	bool irq_wake;
	bool release_read;

	/* Whether NFC, rather than the secure element, holds the enable line. */
	bool nfc_powered;
	bool nfc_enabled;
	bool downloading;

	wait_queue_head_t ese_wait;
	bool ese_pending;
	bool ese_protected;
	u8 ese_owner;
	u8 ese_oid;
	u8 ese_status;

	u32 info;
};

static void sn100_set_irq(struct sn100 *nfc, bool enable)
{
	guard(spinlock_irqsave)(&nfc->irq_lock);
	if (nfc->irq_enabled == enable)
		return;
	WRITE_ONCE(nfc->irq_enabled, enable);
	if (enable)
		enable_irq(nfc->client->irq);
	else
		disable_irq_nosync(nfc->client->irq);
}

static irqreturn_t sn100_irq(int irq, void *data)
{
	struct sn100 *nfc = data;

	if (device_may_wakeup(&nfc->client->dev))
		pm_wakeup_event(&nfc->client->dev, SN100_WAKEUP_MS);
	sn100_set_irq(nfc, false);
	wake_up(&nfc->read_wait);

	return IRQ_HANDLED;
}

static void sn100_set_gpio(struct gpio_desc *gpio, int value)
{
	gpiod_set_value_cansleep(gpio, value);
	usleep_range(SN100_GPIO_SETTLE_US, SN100_GPIO_SETTLE_US + 100);
}

static void sn100_set_enable(struct sn100 *nfc, int value)
{
	if (gpiod_get_value_cansleep(nfc->enable) != value)
		sn100_set_gpio(nfc->enable, value);
}

static bool sn100_reader_wakes(const struct sn100 *nfc)
{
	return !READ_ONCE(nfc->irq_enabled) || READ_ONCE(nfc->release_read);
}

/*
 * Wait until the controller has data. Returns 1 if it does, 0 if the reader
 * has to leave because the file is being closed, or a negative error code.
 */
static int sn100_wait_data(struct sn100 *nfc, unsigned int timeout_ms)
{
	unsigned long timeout = msecs_to_jiffies(timeout_ms);
	long ret;

	for (;;) {
		if (gpiod_get_value_cansleep(nfc->irq_gpio) > 0)
			return 1;

		sn100_set_irq(nfc, true);
		if (gpiod_get_value_cansleep(nfc->irq_gpio) <= 0) {
			if (timeout) {
				ret = wait_event_interruptible_timeout(nfc->read_wait,
								       sn100_reader_wakes(nfc),
								       timeout);
				if (!ret)
					ret = -ETIMEDOUT;
			} else {
				ret = wait_event_interruptible(nfc->read_wait,
							       sn100_reader_wakes(nfc));
			}
			/* A frozen reader still needs the interrupt for wakeup. */
			if (ret < 0)
				return ret;
		}
		sn100_set_irq(nfc, false);

		if (gpiod_get_value_cansleep(nfc->irq_gpio) > 0)
			return 1;
		if (READ_ONCE(nfc->release_read))
			return 0;
		if (gpiod_get_value_cansleep(nfc->enable) <= 0)
			return -EIO;
	}
}

static int sn100_recv(struct sn100 *nfc, u8 *buf, size_t count, unsigned int timeout_ms)
{
	int ret;

	ret = sn100_wait_data(nfc, timeout_ms);
	if (ret <= 0)
		return ret;

	return i2c_master_recv(nfc->client, buf, count);
}

static int sn100_send(struct sn100 *nfc, const u8 *buf, size_t count, unsigned int tries)
{
	unsigned int i;
	int ret;

	/* A command can reset the controller, so let a parallel read finish. */
	for (i = 0; i < SN100_WRITE_IRQ_POLLS; i++) {
		if (gpiod_get_value_cansleep(nfc->irq_gpio) <= 0)
			break;
		usleep_range(SN100_RETRY_US, SN100_RETRY_US + 100);
	}

	/* The controller does not answer the first transfer in standby. */
	do {
		ret = i2c_master_send(nfc->client, buf, count);
		if (ret == count)
			return ret;
		usleep_range(SN100_RETRY_US, SN100_RETRY_US + 100);
	} while (--tries);

	return ret < 0 ? ret : -EIO;
}

/* Read the rest of the answer to an eSE command. */
static int sn100_ese_read_status(struct sn100 *nfc, const u8 *header)
{
	u8 status;
	int ret;

	if (header[0] != SN100_PROP_RSP || header[1] != nfc->ese_oid || header[2] != 1)
		return -EINVAL;
	ret = sn100_recv(nfc, &status, sizeof(status), SN100_RSP_MS);
	if (ret != sizeof(status))
		return ret < 0 ? ret : -EIO;

	nfc->ese_status = status;
	return 0;
}

static ssize_t sn100_read(struct file *file, char __user *buf, size_t count, loff_t *pos)
{
	struct sn100 *nfc = container_of(file->private_data, struct sn100, misc);
	int ret;

	if (!count)
		return 0;
	count = min_t(size_t, count, SN100_READ_MAX);

	guard(mutex)(&nfc->read_lock);
	if (file->f_flags & O_NONBLOCK)
		ret = i2c_master_recv(nfc->client, nfc->rx_buf, count);
	else
		ret = sn100_recv(nfc, nfc->rx_buf, count, 0);
	if (ret <= 0)
		return ret;

	/* The NFC HAL did not send this command and must not see the answer. */
	if (READ_ONCE(nfc->ese_pending) && ret >= SN100_HDR_LEN &&
	    nfc->rx_buf[0] == SN100_PROP_RSP && nfc->rx_buf[1] == nfc->ese_oid) {
		if (sn100_ese_read_status(nfc, nfc->rx_buf))
			nfc->ese_status = U8_MAX;
		WRITE_ONCE(nfc->ese_pending, false);
		wake_up_interruptible(&nfc->ese_wait);
		return 0;
	}

	return copy_to_user(buf, nfc->rx_buf, ret) ? -EFAULT : ret;
}

static ssize_t sn100_write(struct file *file, const char __user *buf, size_t count, loff_t *pos)
{
	struct sn100 *nfc = container_of(file->private_data, struct sn100, misc);

	if (!count)
		return 0;
	count = min_t(size_t, count, SN100_WRITE_MAX);

	guard(mutex)(&nfc->write_lock);
	if (copy_from_user(nfc->tx_buf, buf, count))
		return -EFAULT;

	return sn100_send(nfc, nfc->tx_buf, count, 1);
}

static int sn100_set_power(struct sn100 *nfc, unsigned long arg)
{
	switch (arg) {
	case SN100_POWER_OFF:
		sn100_set_irq(nfc, false);
		sn100_set_gpio(nfc->download, 0);
		sn100_set_enable(nfc, 0);
		nfc->nfc_powered = false;
		nfc->downloading = false;
		return 0;
	case SN100_POWER_ON:
		sn100_set_irq(nfc, true);
		sn100_set_gpio(nfc->download, 0);
		sn100_set_enable(nfc, 1);
		nfc->nfc_powered = true;
		nfc->downloading = false;
		return 0;
	case SN100_DOWNLOAD_RESET:
		sn100_set_irq(nfc, false);
		sn100_set_gpio(nfc->download, 1);
		nfc->downloading = true;
		sn100_set_enable(nfc, 0);
		sn100_set_enable(nfc, 1);
		sn100_set_irq(nfc, true);
		return 0;
	case SN100_DOWNLOAD_HIGH:
		sn100_set_gpio(nfc->download, 1);
		nfc->downloading = true;
		return 0;
	case SN100_HARD_RESET:
		sn100_set_irq(nfc, false);
		sn100_set_enable(nfc, 0);
		sn100_set_enable(nfc, 1);
		sn100_set_irq(nfc, true);
		return 0;
	case SN100_DOWNLOAD_LOW:
		sn100_set_gpio(nfc->download, 0);
		nfc->downloading = false;
		return 0;
	case SN100_NFC_ENABLE:
	case SN100_NFC_DISABLE:
		nfc->nfc_enabled = arg == SN100_NFC_ENABLE;
		return 0;
	default:
		return -ENOIOCTLCMD;
	}
}

static int sn100_ese_power(struct sn100 *nfc, unsigned long arg)
{
	switch (arg) {
	case SN100_ESE_ON:
		/* Remember whether to leave the line high for NFC afterwards. */
		nfc->nfc_powered = gpiod_get_value_cansleep(nfc->enable) > 0;
		sn100_set_enable(nfc, 1);
		return 0;
	case SN100_ESE_OFF:
		if (!nfc->nfc_powered)
			sn100_set_enable(nfc, 0);
		return 0;
	case SN100_ESE_STATE:
		return gpiod_get_value_cansleep(nfc->enable);
	default:
		return -ENOIOCTLCMD;
	}
}

static int sn100_ese_transfer(struct sn100 *nfc, const u8 *cmd, size_t len)
{
	u8 header[SN100_HDR_LEN];
	long ret;

	if (nfc->downloading)
		return -EBUSY;
	if (gpiod_get_value_cansleep(nfc->enable) <= 0)
		return -ENODEV;

	nfc->ese_oid = cmd[1];
	/* The NFC HAL's reader picks up the answer while NFC is on. */
	if (nfc->nfc_enabled)
		WRITE_ONCE(nfc->ese_pending, true);
	ret = sn100_send(nfc, cmd, len, SN100_WRITE_RETRIES);
	if (ret < 0)
		goto out;

	if (nfc->nfc_enabled) {
		ret = wait_event_interruptible_timeout(nfc->ese_wait,
						       !READ_ONCE(nfc->ese_pending),
						       msecs_to_jiffies(SN100_RSP_MS));
		ret = ret > 0 ? 0 : ret ?: -ETIMEDOUT;
	} else {
		ret = sn100_recv(nfc, header, sizeof(header), SN100_ESE_RSP_MS);
		if (ret == sizeof(header))
			ret = sn100_ese_read_status(nfc, header);
		else if (ret >= 0)
			ret = -EIO;
		sn100_set_irq(nfc, false);
	}
out:
	WRITE_ONCE(nfc->ese_pending, false);
	return ret;
}

static int sn100_ese_command(struct sn100 *nfc, void __user *uarg)
{
	struct sn100_ese_request req;
	struct sn100_ese_arg arg;
	u8 cmd[SN100_HDR_LEN + 1] = { SN100_PROP_CMD };
	size_t len = SN100_HDR_LEN;
	int ret;

	if (copy_from_user(&arg, uarg, sizeof(arg)) ||
	    copy_from_user(&req, u64_to_user_ptr(arg.buf), sizeof(req)))
		return -EFAULT;

	guard(mutex)(&nfc->write_lock);
	/* Only the owner of the reset protection may reset or unprotect. */
	if (req.sub_cmd <= SN100_ESE_UNPROTECT && nfc->ese_protected &&
	    req.src != nfc->ese_owner)
		return -EACCES;

	switch (req.sub_cmd) {
	case SN100_ESE_RESET:
		cmd[1] = SN100_OID_COLD_RESET;
		break;
	case SN100_ESE_PROTECT:
		if (nfc->ese_protected)
			return 0;
		fallthrough;
	case SN100_ESE_UNPROTECT:
		cmd[1] = SN100_OID_PROTECT;
		cmd[2] = 1;
		cmd[3] = req.sub_cmd == SN100_ESE_PROTECT;
		len++;
		break;
	default:
		return -ENOIOCTLCMD;
	}

	ret = sn100_ese_transfer(nfc, cmd, len);
	if (ret)
		return ret;

	if (req.sub_cmd != SN100_ESE_RESET) {
		nfc->ese_protected = req.sub_cmd == SN100_ESE_PROTECT;
		nfc->ese_owner = nfc->ese_protected ? req.src : SN100_SRC_NONE;
	}
	return nfc->ese_status;
}

/* Two bits for each of the interrupt, enable, clock request and download lines. */
static int sn100_gpio_status(struct sn100 *nfc, u32 __user *uarg)
{
	struct gpio_desc *gpios[] = {
		nfc->irq_gpio, nfc->enable, nfc->clkreq, nfc->download,
	};
	u32 status = 0;

	for (unsigned int i = 0; i < ARRAY_SIZE(gpios); i++) {
		int value = gpiod_get_value_cansleep(gpios[i]);

		status |= (u32)(value < 0 ? 2 : value) << (2 * i);
	}

	return put_user(status, uarg);
}

static long sn100_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct sn100 *nfc = container_of(file->private_data, struct sn100, misc);

	switch (cmd) {
	case SN100_SET_PWR:
		return sn100_set_power(nfc, arg);
	case SN100_ESE_SET_PWR:
		return sn100_ese_power(nfc, arg);
	case SN100_ESE_GET_PWR:
		return sn100_ese_power(nfc, SN100_ESE_STATE);
	case SN100_READ_PENDING:
		if (arg > 1)
			return -EINVAL;
		if (arg)
			nfc->downloading = false;
		return 0;
	case SN100_GET_GPIO_STATUS:
		return sn100_gpio_status(nfc, (u32 __user *)arg);
	case SN100_ESE_COLD_RESET:
		return sn100_ese_command(nfc, (void __user *)arg);
	case SN100_GET_INFO:
		/* The version is the return value, also when its top bit is set. */
		return (int)nfc->info;
	default:
		return -ENOIOCTLCMD;
	}
}

static int sn100_open(struct inode *inode, struct file *file)
{
	struct sn100 *nfc = container_of(file->private_data, struct sn100, misc);

	guard(mutex)(&nfc->open_lock);
	if (!nfc->users++) {
		sn100_set_gpio(nfc->download, 0);
		sn100_set_irq(nfc, true);
	}
	return 0;
}

/* Closing the file has to end a blocked read of another thread. */
static int sn100_flush(struct file *file, fl_owner_t id)
{
	struct sn100 *nfc = container_of(file->private_data, struct sn100, misc);

	if (!mutex_trylock(&nfc->read_lock)) {
		WRITE_ONCE(nfc->release_read, true);
		sn100_set_irq(nfc, false);
		wake_up(&nfc->read_wait);
		mutex_lock(&nfc->read_lock);
		WRITE_ONCE(nfc->release_read, false);
	}
	mutex_unlock(&nfc->read_lock);
	return 0;
}

static int sn100_release(struct inode *inode, struct file *file)
{
	struct sn100 *nfc = container_of(file->private_data, struct sn100, misc);

	guard(mutex)(&nfc->open_lock);
	if (!--nfc->users) {
		sn100_set_irq(nfc, false);
		sn100_set_gpio(nfc->download, 0);
	}
	return 0;
}

/* Without poll(), select() in the NFC HAL goes straight to the blocking read. */
static const struct file_operations sn100_fops = {
	.owner = THIS_MODULE,
	.open = sn100_open,
	.flush = sn100_flush,
	.release = sn100_release,
	.read = sn100_read,
	.write = sn100_write,
	.unlocked_ioctl = sn100_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static void sn100_set_info(struct sn100 *nfc, u8 chip, u8 rom, u8 major, u8 minor)
{
	nfc->info = chip | rom << 8 | major << 16 | (u32)minor << 24;
	dev_info(&nfc->client->dev, "chip %#x, ROM %#x, firmware %x.%x\n",
		 chip, rom, major, minor);
}

static int sn100_read_nci_version(struct sn100 *nfc)
{
	static const u8 core_reset[] = { 0x20, 0x00, 0x01, 0x00 };
	u8 *rsp = nfc->rx_buf;
	unsigned int len;
	int ret;

	memcpy(nfc->tx_buf, core_reset, sizeof(core_reset));
	ret = sn100_send(nfc, nfc->tx_buf, sizeof(core_reset), 1);
	if (ret < 0)
		return ret;
	usleep_range(SN100_GPIO_SETTLE_US, SN100_GPIO_SETTLE_US + 100);

	ret = sn100_recv(nfc, rsp, sizeof(core_reset), SN100_RSP_MS);
	if (ret != sizeof(core_reset) || rsp[0] != SN100_NCI_RSP)
		return ret < 0 ? ret : -EIO;

	ret = sn100_recv(nfc, rsp, SN100_RESET_NTF_LEN, SN100_RSP_MS);
	if (ret != SN100_RESET_NTF_LEN || rsp[0] != SN100_NCI_NTF)
		return ret < 0 ? ret : -EIO;
	len = SN100_HDR_LEN + rsp[2];
	if (rsp[2] < 4 || len > SN100_RESET_NTF_LEN)
		return -EIO;

	sn100_set_info(nfc, rsp[len - 4], rsp[len - 3], rsp[len - 2], rsp[len - 1]);
	return 0;
}

/* An interrupted firmware update leaves only the boot loader to ask. */
static int sn100_read_loader_version(struct sn100 *nfc)
{
	static const u8 get_version[] = { 0x00, 0x04, 0xf1, 0x00, 0x00, 0x00, 0x6e, 0xef };
	u8 *rsp = nfc->rx_buf;
	int ret;

	memcpy(nfc->tx_buf, get_version, sizeof(get_version));
	ret = sn100_send(nfc, nfc->tx_buf, sizeof(get_version), SN100_WRITE_RETRIES);
	if (ret < 0)
		return ret;
	ret = sn100_recv(nfc, rsp, SN100_DL_VERSION_LEN, SN100_RSP_MS);
	if (ret != SN100_DL_VERSION_LEN || rsp[0])
		return ret < 0 ? ret : -EIO;

	sn100_set_info(nfc, rsp[3], rsp[4], rsp[7], rsp[6]);
	return 0;
}

static int sn100_identify(struct sn100 *nfc)
{
	int ret;

	sn100_set_gpio(nfc->enable, 0);
	sn100_set_gpio(nfc->enable, 1);
	ret = sn100_read_nci_version(nfc);
	if (ret) {
		sn100_set_gpio(nfc->download, 1);
		sn100_set_gpio(nfc->enable, 0);
		sn100_set_gpio(nfc->enable, 1);
		ret = sn100_read_loader_version(nfc);
		sn100_set_gpio(nfc->download, 0);
	}
	sn100_set_irq(nfc, false);
	sn100_set_gpio(nfc->enable, 0);
	if (!ret) {
		sn100_set_gpio(nfc->enable, 1);
		nfc->nfc_powered = true;
	}

	return ret;
}

static int sn100_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct sn100 *nfc;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_I2C))
		return -EOPNOTSUPP;
	if (client->irq <= 0)
		return dev_err_probe(dev, -EINVAL, "missing interrupt\n");

	nfc = devm_kzalloc(dev, sizeof(*nfc), GFP_KERNEL);
	if (!nfc)
		return -ENOMEM;
	nfc->rx_buf = devm_kmalloc(dev, SN100_READ_MAX, GFP_KERNEL);
	nfc->tx_buf = devm_kmalloc(dev, SN100_WRITE_MAX, GFP_KERNEL);
	if (!nfc->rx_buf || !nfc->tx_buf)
		return -ENOMEM;

	nfc->irq_gpio = devm_gpiod_get(dev, "irq", GPIOD_IN);
	if (IS_ERR(nfc->irq_gpio))
		return dev_err_probe(dev, PTR_ERR(nfc->irq_gpio), "failed to get IRQ GPIO\n");
	nfc->enable = devm_gpiod_get(dev, "enable", GPIOD_OUT_LOW);
	if (IS_ERR(nfc->enable))
		return dev_err_probe(dev, PTR_ERR(nfc->enable), "failed to get enable GPIO\n");
	nfc->download = devm_gpiod_get(dev, "firmware", GPIOD_OUT_LOW);
	if (IS_ERR(nfc->download))
		return dev_err_probe(dev, PTR_ERR(nfc->download), "failed to get firmware GPIO\n");
	nfc->clkreq = devm_gpiod_get(dev, "clock-request", GPIOD_IN);
	if (IS_ERR(nfc->clkreq))
		return dev_err_probe(dev, PTR_ERR(nfc->clkreq),
				     "failed to get clock request GPIO\n");

	nfc->client = client;
	nfc->ese_owner = SN100_SRC_NONE;
	mutex_init(&nfc->open_lock);
	mutex_init(&nfc->read_lock);
	mutex_init(&nfc->write_lock);
	spin_lock_init(&nfc->irq_lock);
	init_waitqueue_head(&nfc->read_wait);
	init_waitqueue_head(&nfc->ese_wait);
	i2c_set_clientdata(client, nfc);

	ret = devm_request_irq(dev, client->irq, sn100_irq, IRQF_NO_AUTOEN, "sn100", nfc);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request interrupt\n");
	device_init_wakeup(dev, true);

	/* Models for India lack the controller. The HAL is not started there. */
	ret = sn100_identify(nfc);
	if (ret)
		dev_warn(dev, "controller did not answer: %pe\n", ERR_PTR(ret));

	nfc->misc = (struct miscdevice) {
		.minor = MISC_DYNAMIC_MINOR,
		.name = "nq-nci",
		.fops = &sn100_fops,
		.parent = dev,
	};
	return misc_register(&nfc->misc);
}

static int sn100_suspend(struct device *dev)
{
	struct sn100 *nfc = dev_get_drvdata(dev);

	if (device_may_wakeup(dev) && READ_ONCE(nfc->irq_enabled) &&
	    !enable_irq_wake(nfc->client->irq))
		nfc->irq_wake = true;
	return 0;
}

static int sn100_resume(struct device *dev)
{
	struct sn100 *nfc = dev_get_drvdata(dev);

	if (nfc->irq_wake) {
		disable_irq_wake(nfc->client->irq);
		nfc->irq_wake = false;
	}
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(sn100_pm_ops, sn100_suspend, sn100_resume);

static const struct of_device_id sn100_of_match[] = {
	{ .compatible = "nxp,sn100u" },
	{ }
};

static struct i2c_driver sn100_driver = {
	.driver = {
		.name = "nxp-sn100",
		.of_match_table = sn100_of_match,
		.pm = pm_sleep_ptr(&sn100_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
		.suppress_bind_attrs = true,
	},
	.probe = sn100_probe,
};
builtin_i2c_driver(sn100_driver);
