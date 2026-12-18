// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi ultrasound proximity on the Qualcomm DSP
 *
 * The phone has no optical proximity sensor. The DSP plays ultrasound through
 * the earpiece, listens to it with a microphone and reports whether something
 * is near. The audio HAL runs the two streams, the sensor HAL reads the result
 * from an IIO device called "distance".
 *
 * Copyright (C) 2018-2021 XiaoMi, Inc.
 */

#include <linux/cleanup.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/kfifo_buf.h>
#include <linux/init.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/oneplus/guacamole.h>
#include <linux/platform_device.h>
#include <linux/pm_wakeup.h>
#include <linux/soc/qcom/apr.h>
#include <linux/timekeeping.h>
#include <linux/unaligned.h>
#include <sound/soc.h>

#include "q6elliptic.h"
#include "q6mius.h"

#define MIUS_WAKE_MS		250
#define MIUS_FAR		5

/* The first word of a command. Values from 64 up are for this driver. */
enum mius_setting {
	MIUS_ENABLE = 64,
	MIUS_RAMP_DOWN,
	MIUS_RX_PORT,
	MIUS_TX_PORT,
	MIUS_MICROPHONE_INDEX = 4,
	MIUS_MODE = 5,
	MIUS_MODE_FLAGS = 6,
	MIUS_CALIBRATION_STATE = 8,
	MIUS_CALIBRATION_PROFILE = 10,
	MIUS_GAIN = 11,
	MIUS_LOG_LEVEL = 12,
	MIUS_SUSPEND = 32,
	MIUS_INPUT = 33,
	MIUS_OUTPUT = 34,
	MIUS_EVENT = 35,
	MIUS_DEBUG_MODE = 38,
	MIUS_CONTEXT = 40,
	MIUS_CAPTURE = 41,
	MIUS_INPUT_CHANNELS = 42,
	MIUS_SETTING_COUNT = 68,
};

struct mius_response {
	__le32 module;
	__le32 id;
	__le32 size;
	__le32 distance;
};

/* The layout the sensor HAL works out from the scan elements. */
struct mius_sample {
	__le16 distance;
	u16 reserved[3];
	aligned_s64 timestamp;
};

/* Held while a command is on its way to the DSP. */
static DEFINE_MUTEX(mius_lock);
static struct device *mius_afe;
static bool mius_offline;
static bool mius_instance_id;
static int mius_settings[MIUS_SETTING_COUNT];

static struct iio_dev *mius_iio;
static struct platform_device *mius_pdev;
static bool mius_far = true;

void q6mius_attach(struct device *dev)
{
	if (oneplus_sm8150_machine() || !sm8150_android_machine())
		return;

	guard(mutex)(&mius_lock);
	mius_afe = dev;
	mius_offline = false;
}

static void mius_forget(struct device *dev, bool detach)
{
	guard(mutex)(&mius_lock);
	if (mius_afe != dev)
		return;
	if (detach)
		mius_afe = NULL;
	mius_offline = true;
	/* Let the HAL start over instead of taking its request for a repeat. */
	mius_settings[MIUS_ENABLE] = 0;
	mius_settings[MIUS_RX_PORT] = 0;
	mius_settings[MIUS_TX_PORT] = 0;
}

void q6mius_detach(struct device *dev)
{
	mius_forget(dev, true);
}

void q6mius_ssr_down(struct device *dev)
{
	mius_forget(dev, false);
}

void q6mius_ssr_up(struct device *dev)
{
	guard(mutex)(&mius_lock);
	if (mius_afe == dev)
		mius_offline = false;
}

void q6mius_set_instance_id_support(bool supported)
{
	guard(mutex)(&mius_lock);
	mius_instance_id = supported;
}

void q6mius_receive(struct device *dev, const struct apr_resp_pkt *pkt)
{
	const struct mius_response *response = pkt->payload;
	struct mius_sample sample = {};
	struct iio_dev *iio = smp_load_acquire(&mius_iio);
	u32 distance;

	if (!iio || pkt->payload_size < (int)sizeof(*response))
		return;

	/* 0 is near and 1 is far. Anything else says that it changed. */
	distance = le32_to_cpu(response->distance);
	mius_far = distance > 1 ? !mius_far : distance;

	sample.distance = cpu_to_le16(mius_far ? MIUS_FAR : 0);
	sample.timestamp = ktime_get_boottime_ns();
	pm_wakeup_event(&mius_pdev->dev, MIUS_WAKE_MS);
	iio_push_to_buffers(iio, &sample);
}

static int mius_send(const __le32 *params, size_t size)
{
	lockdep_assert_held(&mius_lock);
	if (!mius_afe || mius_offline)
		return -ENODEV;
	/* The DSP module is at the same place as the one of Elliptic Labs. */
	return q6afe_elliptic_set_param(mius_afe, mius_instance_id, params, size);
}

static int mius_set(enum mius_setting setting, int value)
{
	const __le32 enable[4] = {
		cpu_to_le32(setting == MIUS_RAMP_DOWN ? -1 : value),
	};
	const __le32 params[3] = { cpu_to_le32(setting), cpu_to_le32(value) };
	int ret;

	guard(mutex)(&mius_lock);
	switch (setting) {
	case MIUS_RAMP_DOWN:
		return value ? mius_send(enable, sizeof(enable)) : 0;
	case MIUS_ENABLE:
		ret = mius_send(enable, sizeof(enable));
		break;
	case MIUS_RX_PORT:
	case MIUS_TX_PORT:
		if (mius_settings[setting] == value)
			return 0;
		if (!mius_afe || mius_offline)
			return -ENODEV;
		ret = q6afe_elliptic_set_pseudo_port(mius_afe, setting == MIUS_RX_PORT,
						     value);
		break;
	default:
		ret = mius_send(params, sizeof(params));
		break;
	}
	if (ret)
		return ret;

	ret = mius_settings[setting] != value;
	mius_settings[setting] = value;
	return ret;
}

static int mius_get_setting(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	const struct soc_mixer_control *mc = (void *)control->private_value;

	guard(mutex)(&mius_lock);
	value->value.integer.value[0] = mius_settings[mc->reg];
	return 0;
}

static int mius_put_setting(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	const struct soc_mixer_control *mc = (void *)control->private_value;
	long setting = value->value.integer.value[0];

	if (setting < 0 || setting > mc->max)
		return -EINVAL;
	return mius_set(mc->reg, setting);
}

static int mius_get_switch(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	const struct soc_enum *e = (void *)control->private_value;

	guard(mutex)(&mius_lock);
	value->value.enumerated.item[0] = mius_settings[e->reg];
	return 0;
}

static int mius_put_switch(struct snd_kcontrol *control, struct snd_ctl_elem_value *value)
{
	const struct soc_enum *e = (void *)control->private_value;
	unsigned int item = value->value.enumerated.item[0];

	if (item >= e->items)
		return -EINVAL;
	return mius_set(e->reg, item);
}

static const char * const mius_on_off[] = { "Off", "On" };
static SOC_ENUM_SINGLE_DECL(mius_enable, MIUS_ENABLE, 0, mius_on_off);
static SOC_ENUM_SINGLE_DECL(mius_ramp_down, MIUS_RAMP_DOWN, 0, mius_on_off);
static SOC_ENUM_SINGLE_DECL(mius_rx_port, MIUS_RX_PORT, 0, mius_on_off);
static SOC_ENUM_SINGLE_DECL(mius_tx_port, MIUS_TX_PORT, 0, mius_on_off);

#define MIUS_SW(_name, _enum) \
	SOC_ENUM_EXT("Mi_Ultrasound " _name, _enum, mius_get_switch, mius_put_switch)
#define MIUS_CTL(_name, _id, _max) \
	SOC_SINGLE_EXT("Mi_Ultrasound " _name, _id, 0, _max, 0, mius_get_setting, mius_put_setting)

static const struct snd_kcontrol_new mius_controls[] = {
	MIUS_SW("Enable", mius_enable),
	MIUS_SW("RampDown", mius_ramp_down),
	MIUS_SW("Rx Port", mius_rx_port),
	MIUS_SW("Tx Port", mius_tx_port),
	MIUS_CTL("Microphone Index", MIUS_MICROPHONE_INDEX, 20),
	MIUS_CTL("Mode", MIUS_MODE, 1023),
	MIUS_CTL("Mode Flags", MIUS_MODE_FLAGS, 256),
	MIUS_CTL("Calibration State", MIUS_CALIBRATION_STATE, 256),
	MIUS_CTL("Calibration Profile", MIUS_CALIBRATION_PROFILE, 256),
	MIUS_CTL("Gain", MIUS_GAIN, 256),
	MIUS_CTL("Log Level", MIUS_LOG_LEVEL, 7),
	MIUS_CTL("Suspend", MIUS_SUSPEND, 1),
	MIUS_CTL("Input", MIUS_INPUT, 1),
	MIUS_CTL("Output", MIUS_OUTPUT, 1),
	MIUS_CTL("Event", MIUS_EVENT, 256),
	MIUS_CTL("Debug Mode", MIUS_DEBUG_MODE, 256),
	MIUS_CTL("Context", MIUS_CONTEXT, INT_MAX),
	MIUS_CTL("Capture", MIUS_CAPTURE, 256),
	MIUS_CTL("Input Channels", MIUS_INPUT_CHANNELS, 256),
};

int q6mius_add_controls(struct snd_soc_component *component)
{
	return snd_soc_add_component_controls(component, mius_controls,
					      ARRAY_SIZE(mius_controls));
}

static int mius_read_raw(struct iio_dev *iio, const struct iio_chan_spec *chan,
			 int *val, int *val2, long mask)
{
	if (mask != IIO_CHAN_INFO_RAW)
		return -EINVAL;
	*val = READ_ONCE(mius_far) ? MIUS_FAR : 0;
	return IIO_VAL_INT;
}

static const struct iio_info mius_iio_info = {
	.read_raw = mius_read_raw,
};

static const struct iio_chan_spec mius_channels[] = {
	{
		.type = IIO_PROXIMITY,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.scan_index = 0,
		.scan_type = {
			.sign = 'u',
			.realbits = 16,
			.storagebits = 16,
			.endianness = IIO_LE,
		},
	},
	IIO_CHAN_SOFT_TIMESTAMP(2),
};

/* Every sample has the distance. The timestamp is optional. */
static const unsigned long mius_scan_masks[] = { BIT(0), 0 };

static int mius_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct iio_dev *iio;
	int ret;

	iio = devm_iio_device_alloc(dev, 0);
	if (!iio)
		return -ENOMEM;

	iio->name = "distance";
	iio->info = &mius_iio_info;
	iio->channels = mius_channels;
	iio->num_channels = ARRAY_SIZE(mius_channels);
	iio->available_scan_masks = mius_scan_masks;
	iio->modes = INDIO_DIRECT_MODE;

	ret = devm_iio_kfifo_buffer_setup(dev, iio, NULL);
	if (ret)
		return ret;

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	ret = devm_iio_device_register(dev, iio);
	if (ret)
		return ret;

	/* Pairs with the acquire in q6mius_receive(). */
	smp_store_release(&mius_iio, iio);
	return 0;
}

static struct platform_driver mius_driver = {
	.probe = mius_probe,
	.driver = {
		.name = "us_prox",
		.suppress_bind_attrs = true,
	},
};

static int __init q6mius_init(void)
{
	int ret;

	if (oneplus_sm8150_machine() || !sm8150_android_machine())
		return 0;

	/* Android's init sets up permissions below us_prox.0. */
	mius_pdev = platform_device_register_simple("us_prox", 0, NULL, 0);
	if (IS_ERR(mius_pdev))
		return PTR_ERR(mius_pdev);

	ret = platform_driver_register(&mius_driver);
	if (ret)
		platform_device_unregister(mius_pdev);
	return ret;
}
device_initcall(q6mius_init);
