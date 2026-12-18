// SPDX-License-Identifier: GPL-2.0-only
/*
 * AKM AK09970 magnetic sensor for the Xiaomi popup camera position
 *
 * The ioctls and register setup follow the 4.14 driver.
 * Copyright (C) 2021 XiaoMi, Inc.
 */

#include <linux/compat.h>
#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/poll.h>
#include <linux/regulator/consumer.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

#define AK09970_REG_WIA		0x00
#define AK09970_WIA1		0x48
#define AK09970_WIA2		0xc0
#define AK09970_REG_ST_XYZ	0x17
#define AK09970_REG_CNTL2	0x21
#define AK09970_10HZ		0x08
#define AK09970_20HZ		0x0a
#define AK09970_50HZ		0x0c
#define AK09970_100HZ		0x0e
#define AK09970_ERRADC		BIT(0)
#define AK09970_ERRXY		BIT(7)

#define AKM_DATA_SIZE		8
/* Data may be ready before the interrupt is on, and the edge is lost then. */
#define AKM_FIRST_READ_MS	20

struct akm09970_data {
	__u8 smr;
	__u8 mode;
	__u8 state;
	__u8 data[AKM_DATA_SIZE];
};

#define AKM_IOC_SET_ACTIVE	_IOW('M', 110, struct akm09970_data)
#define AKM_IOC_SET_MODE	_IOW('M', 111, struct akm09970_data)
#define AKM_IOC_GET_SENSEDATA	_IOR('M', 113, struct akm09970_data)
#define AKM_IOC_GET_SENSSMR	_IOR('M', 114, struct akm09970_data)

struct akm09970 {
	struct i2c_client *client;
	struct miscdevice miscdev;
	struct regulator *vdd;
	struct gpio_desc *reset;
	struct delayed_work first_read;
	wait_queue_head_t wait;

	/* Serialize power changes. */
	struct mutex lock;
	/* Protects the last sample. */
	struct mutex data_lock;
	u8 data[AKM_DATA_SIZE];
	u8 rate;
	bool active;
	bool ready;
};

static int akm09970_power(struct akm09970 *akm, bool on)
{
	int ret;

	if (!on) {
		gpiod_set_value_cansleep(akm->reset, 1);
		return regulator_disable(akm->vdd);
	}

	ret = regulator_enable(akm->vdd);
	if (ret)
		return ret;
	usleep_range(50, 100);
	gpiod_set_value_cansleep(akm->reset, 0);
	usleep_range(100, 200);
	return 0;
}

static void akm09970_read(struct akm09970 *akm)
{
	u8 data[AKM_DATA_SIZE];
	int ret;

	ret = i2c_smbus_read_i2c_block_data(akm->client, AK09970_REG_ST_XYZ,
					    sizeof(data), data);
	if (ret != sizeof(data)) {
		dev_err_ratelimited(&akm->client->dev, "failed to read data: %d\n", ret);
		return;
	}
	if (data[0] & AK09970_ERRADC || data[1] & AK09970_ERRXY)
		dev_warn_ratelimited(&akm->client->dev, "sensor overflow\n");

	scoped_guard(mutex, &akm->data_lock) {
		memcpy(akm->data, data, sizeof(data));
		akm->ready = true;
	}
	wake_up(&akm->wait);
}

static irqreturn_t akm09970_irq(int irq, void *data)
{
	akm09970_read(data);
	return IRQ_HANDLED;
}

static void akm09970_first_read(struct work_struct *work)
{
	akm09970_read(container_of(work, struct akm09970, first_read.work));
}

static u8 akm09970_rate(u8 hz)
{
	if (hz >= 100)
		return AK09970_100HZ;
	if (hz >= 50)
		return AK09970_50HZ;
	if (hz >= 20)
		return AK09970_20HZ;
	return AK09970_10HZ;
}

static int akm09970_set_active(struct akm09970 *akm, bool on)
{
	struct i2c_client *client = akm->client;
	int ret;

	guard(mutex)(&akm->lock);
	if (akm->active == on)
		return 0;

	if (!on) {
		disable_irq(client->irq);
		cancel_delayed_work_sync(&akm->first_read);
		akm->active = false;
		i2c_smbus_write_byte_data(client, AK09970_REG_CNTL2, 0);
		return akm09970_power(akm, false);
	}

	ret = akm09970_power(akm, true);
	if (ret)
		return ret;
	ret = i2c_smbus_write_byte_data(client, AK09970_REG_CNTL2, akm->rate);
	if (ret) {
		akm09970_power(akm, false);
		return ret;
	}
	akm->active = true;
	enable_irq(client->irq);
	schedule_delayed_work(&akm->first_read, msecs_to_jiffies(AKM_FIRST_READ_MS));
	return 0;
}

static struct akm09970 *akm09970_from_file(struct file *file)
{
	return container_of(file->private_data, struct akm09970, miscdev);
}

static int akm09970_open(struct inode *inode, struct file *file)
{
	return nonseekable_open(inode, file);
}

static __poll_t akm09970_poll(struct file *file, poll_table *wait)
{
	struct akm09970 *akm = akm09970_from_file(file);

	poll_wait(file, &akm->wait, wait);
	/* Do not sleep on a mutex between registering and checking. */
	if (!xchg(&akm->ready, false))
		return 0;
	return EPOLLIN | EPOLLRDNORM;
}

static long akm09970_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct akm09970 *akm = akm09970_from_file(file);
	void __user *user = (void __user *)arg;
	struct akm09970_data data = {};

	switch (cmd) {
	case AKM_IOC_SET_ACTIVE:
		if (copy_from_user(&data, user, sizeof(data)))
			return -EFAULT;
		return akm09970_set_active(akm, data.state);
	case AKM_IOC_SET_MODE:
		if (copy_from_user(&data, user, sizeof(data)))
			return -EFAULT;
		/* Takes effect the next time the sensor is activated. */
		scoped_guard(mutex, &akm->lock)
			akm->rate = akm09970_rate(data.mode);
		return 0;
	case AKM_IOC_GET_SENSEDATA:
		scoped_guard(mutex, &akm->data_lock)
			memcpy(data.data, akm->data, sizeof(data.data));
		fallthrough;
	case AKM_IOC_GET_SENSSMR:
		return copy_to_user(user, &data, sizeof(data)) ? -EFAULT : 0;
	default:
		return -ENOTTY;
	}
}

static const struct file_operations akm09970_fops = {
	.owner = THIS_MODULE,
	.open = akm09970_open,
	.poll = akm09970_poll,
	.unlocked_ioctl = akm09970_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static int akm09970_check_id(struct akm09970 *akm)
{
	u8 id[2];
	int ret;

	ret = akm09970_power(akm, true);
	if (ret)
		return ret;
	ret = i2c_smbus_read_i2c_block_data(akm->client, AK09970_REG_WIA, sizeof(id), id);
	akm09970_power(akm, false);
	if (ret < 0)
		return ret;
	if (ret != sizeof(id) || id[0] != AK09970_WIA1 || id[1] != AK09970_WIA2)
		return -ENODEV;
	return 0;
}

static int akm09970_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct akm09970 *akm;
	int ret;

	if (!i2c_check_functionality(client->adapter, I2C_FUNC_SMBUS_I2C_BLOCK |
				     I2C_FUNC_SMBUS_BYTE_DATA))
		return -EOPNOTSUPP;

	akm = devm_kzalloc(dev, sizeof(*akm), GFP_KERNEL);
	if (!akm)
		return -ENOMEM;

	akm->client = client;
	akm->rate = AK09970_100HZ;
	mutex_init(&akm->lock);
	mutex_init(&akm->data_lock);
	init_waitqueue_head(&akm->wait);
	INIT_DELAYED_WORK(&akm->first_read, akm09970_first_read);
	i2c_set_clientdata(client, akm);

	akm->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(akm->vdd))
		return dev_err_probe(dev, PTR_ERR(akm->vdd), "missing supply\n");
	akm->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(akm->reset))
		return dev_err_probe(dev, PTR_ERR(akm->reset), "missing reset GPIO\n");

	ret = akm09970_check_id(akm);
	if (ret)
		return dev_err_probe(dev, ret, "sensor not found\n");

	ret = devm_request_threaded_irq(dev, client->irq, NULL, akm09970_irq,
					IRQF_ONESHOT | IRQF_NO_AUTOEN, "akm09970", akm);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request interrupt\n");

	akm->miscdev.minor = MISC_DYNAMIC_MINOR;
	akm->miscdev.name = "akm09970";
	akm->miscdev.fops = &akm09970_fops;
	akm->miscdev.parent = dev;
	return misc_register(&akm->miscdev);
}

static const struct of_device_id akm09970_of_match[] = {
	{ .compatible = "asahi-kasei,ak09970" },
	{ }
};

static struct i2c_driver akm09970_driver = {
	.probe = akm09970_probe,
	.driver = {
		.name = "akm09970",
		.of_match_table = akm09970_of_match,
		.suppress_bind_attrs = true,
	},
};
builtin_i2c_driver(akm09970_driver);

MODULE_DESCRIPTION("AKM AK09970 magnetic sensor");
MODULE_LICENSE("GPL");
