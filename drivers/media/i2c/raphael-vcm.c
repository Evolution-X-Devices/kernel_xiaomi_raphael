// SPDX-License-Identifier: GPL-2.0-only
/*
 * Dynamic CamX CCI lens actuator (VCM) driver for Xiaomi Mi 9T Pro /
 * Redmi K20 Pro (raphael): main wide (slot 0) and 2x telephoto (slot 1).
 */

#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/regulator/consumer.h>

#include <media/i2c/raphael-vcm.h>
#include <media/v4l2-async.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-device.h>

struct raphael_vcm {
	struct v4l2_subdev sd;
	struct v4l2_ctrl_handler ctrls;
	struct i2c_adapter *adapter;
	struct regulator *vaf;
	struct regulator *vio;
	int slot_index;
	u8 active_addr;
	bool powered;
};

static const struct v4l2_subdev_ops raphael_vcm_ops = { };

int raphael_vcm_slot(struct v4l2_subdev *sd)
{
	const struct raphael_vcm *vcm = container_of(sd, struct raphael_vcm, sd);

	return sd->ops == &raphael_vcm_ops ? vcm->slot_index : -1;
}

static int raphael_vcm_power_off_locked(struct raphael_vcm *vcm)
{
	if (!vcm->powered)
		return 0;

	vcm->active_addr = 0;
	if (vcm->vaf)
		regulator_disable(vcm->vaf);
	if (vcm->vio)
		regulator_disable(vcm->vio);
	vcm->powered = false;
	fsleep(1000);
	return 0;
}

int raphael_vcm_enable(struct v4l2_subdev *sd, u8 slave_addr)
{
	struct raphael_vcm *vcm = container_of(sd, struct raphael_vcm, sd);
	int ret;

	if (!slave_addr || slave_addr > 0x7f)
		return -EINVAL;

	guard(mutex)(vcm->ctrls.lock);
	if (vcm->powered) {
		vcm->active_addr = slave_addr;
		return 0;
	}

	if (vcm->vio) {
		ret = regulator_enable(vcm->vio);
		if (ret)
			return ret;
	}
	if (vcm->vaf) {
		ret = regulator_enable(vcm->vaf);
		if (ret) {
			if (vcm->vio)
				regulator_disable(vcm->vio);
			return ret;
		}
	}

	vcm->powered = true;
	vcm->active_addr = slave_addr;
	fsleep(5000);
	return 0;
}

int raphael_vcm_disable(struct v4l2_subdev *sd)
{
	struct raphael_vcm *vcm = container_of(sd, struct raphael_vcm, sd);

	guard(mutex)(vcm->ctrls.lock);
	return raphael_vcm_power_off_locked(vcm);
}

int raphael_vcm_write(struct v4l2_subdev *sd, u16 reg, u16 val, bool word)
{
	struct raphael_vcm *vcm = container_of(sd, struct raphael_vcm, sd);
	u8 buf[3];
	struct i2c_msg msg = {
		.buf = buf,
		.len = word ? 3 : 2,
	};
	int ret;

	guard(mutex)(vcm->ctrls.lock);
	if (!vcm->powered || !vcm->active_addr)
		return -EPIPE;

	msg.addr = vcm->active_addr;
	buf[0] = (u8)reg;
	if (word) {
		buf[1] = (u8)(val >> 8);
		buf[2] = (u8)(val & 0xff);
	} else {
		buf[1] = (u8)(val & 0xff);
	}

	ret = i2c_transfer(vcm->adapter, &msg, 1);
	return ret == 1 ? 0 : (ret < 0 ? ret : -EIO);
}

static int raphael_vcm_s_ctrl(struct v4l2_ctrl *ctrl)
{
	if (ctrl->id == V4L2_CID_FOCUS_ABSOLUTE)
		return 0;
	return -EINVAL;
}

static const struct v4l2_ctrl_ops raphael_vcm_ctrl_ops = {
	.s_ctrl = raphael_vcm_s_ctrl,
};

static int raphael_vcm_registered(struct v4l2_subdev *sd)
{
	v4l2_subdev_notify(sd, RAPHAEL_VCM_REGISTERED, NULL);
	return 0;
}

static void raphael_vcm_unregistered(struct v4l2_subdev *sd)
{
	v4l2_subdev_notify(sd, RAPHAEL_VCM_UNREGISTERED, NULL);
	raphael_vcm_disable(sd);
}

static const struct v4l2_subdev_internal_ops raphael_vcm_internal_ops = {
	.registered = raphael_vcm_registered,
	.unregistered = raphael_vcm_unregistered,
};

static int raphael_vcm_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct raphael_vcm *vcm;
	u32 slot_idx = 0;
	int ret;

	vcm = devm_kzalloc(dev, sizeof(*vcm), GFP_KERNEL);
	if (!vcm)
		return -ENOMEM;

	if (of_device_is_compatible(dev_of_node(dev), "xiaomi,raphael-tele-vcm"))
		slot_idx = 1;
	of_property_read_u32(dev_of_node(dev), "xiaomi,slot-index", &slot_idx);
	if (slot_idx > 1)
		return -EINVAL;

	vcm->slot_index = (int)slot_idx;
	vcm->adapter = client->adapter;

	vcm->vaf = devm_regulator_get_optional(dev, "vaf");
	if (IS_ERR(vcm->vaf)) {
		if (PTR_ERR(vcm->vaf) != -ENODEV)
			return PTR_ERR(vcm->vaf);
		vcm->vaf = NULL;
	}

	vcm->vio = devm_regulator_get_optional(dev, "vio");
	if (IS_ERR(vcm->vio)) {
		if (PTR_ERR(vcm->vio) != -ENODEV)
			return PTR_ERR(vcm->vio);
		vcm->vio = NULL;
	}

	v4l2_i2c_subdev_init(&vcm->sd, client, &raphael_vcm_ops);
	vcm->sd.internal_ops = &raphael_vcm_internal_ops;
	vcm->sd.flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	vcm->sd.entity.function = MEDIA_ENT_F_LENS;

	v4l2_ctrl_handler_init(&vcm->ctrls, 1);
	v4l2_ctrl_new_std(&vcm->ctrls, &raphael_vcm_ctrl_ops,
			  V4L2_CID_FOCUS_ABSOLUTE, 0, 1023, 1, 0);
	if (vcm->ctrls.error) {
		ret = vcm->ctrls.error;
		v4l2_ctrl_handler_free(&vcm->ctrls);
		return ret;
	}
	vcm->sd.ctrl_handler = &vcm->ctrls;

	ret = media_entity_pads_init(&vcm->sd.entity, 0, NULL);
	if (ret) {
		v4l2_ctrl_handler_free(&vcm->ctrls);
		return ret;
	}

	ret = v4l2_async_register_subdev(&vcm->sd);
	if (ret) {
		media_entity_cleanup(&vcm->sd.entity);
		v4l2_ctrl_handler_free(&vcm->ctrls);
		return ret;
	}

	return 0;
}

static void raphael_vcm_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);
	struct raphael_vcm *vcm = container_of(sd, struct raphael_vcm, sd);

	v4l2_async_unregister_subdev(sd);
	raphael_vcm_disable(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(&vcm->ctrls);
}

static const struct of_device_id raphael_vcm_of_match[] = {
	{ .compatible = "xiaomi,raphael-wide-vcm" },
	{ .compatible = "xiaomi,raphael-tele-vcm" },
	{ }
};
MODULE_DEVICE_TABLE(of, raphael_vcm_of_match);

static struct i2c_driver raphael_vcm_driver = {
	.driver = {
		.name = "raphael-vcm",
		.of_match_table = raphael_vcm_of_match,
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = raphael_vcm_probe,
	.remove = raphael_vcm_remove,
};
module_i2c_driver(raphael_vcm_driver);

MODULE_DESCRIPTION("Xiaomi raphael CamX lens actuator driver");
MODULE_LICENSE("GPL");
