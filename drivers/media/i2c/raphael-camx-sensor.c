// SPDX-License-Identifier: GPL-2.0-only
/*
 * Sequence-driven CamX camera sensor driver for Xiaomi Mi 9T Pro /
 * Redmi K20 Pro (raphael): IMX586, S5K3M5, S5K3T2, and S5K3L6.
 */

#include <linux/clk.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/pm_runtime.h>
#include <linux/regulator/consumer.h>

#include <media/i2c/raphael-camx-sensor.h>
#include <media/mipi-csi2.h>
#include <media/v4l2-cci.h>
#include <media/v4l2-ctrls.h>
#include <media/v4l2-fwnode.h>
#include <media/v4l2-subdev.h>

#define RAPHAEL_XCLK_HZ			19200000UL
#define RAPHAEL_MAX_STREAM_WRITES	32

enum raphael_supply_id {
	RAPHAEL_SUP_VIO,
	RAPHAEL_SUP_VANA,
	RAPHAEL_SUP_VDIG,
	RAPHAEL_SUP_CUSTOM1,
	RAPHAEL_SUP_CUSTOM2,
	RAPHAEL_NUM_SUPPLIES,
};

static const char * const raphael_supply_names[RAPHAEL_NUM_SUPPLIES] = {
	[RAPHAEL_SUP_VIO] = "vio",
	[RAPHAEL_SUP_VANA] = "vana",
	[RAPHAEL_SUP_VDIG] = "vdig",
	[RAPHAEL_SUP_CUSTOM1] = "vcustom1",
	[RAPHAEL_SUP_CUSTOM2] = "vcustom2",
};

struct raphael_sensor_desc {
	const char *name;
	u32 code;
	u32 width;
	u32 height;
	u32 hts;
	u32 vts;
	u32 pixel_rate;
	s64 link_freq;
	u16 chip_id_reg;
	u16 chip_id;
};

static const struct raphael_sensor_desc raphael_imx586_desc = {
	.name = "imx586",
	.code = MEDIA_BUS_FMT_SBGGR10_1X10,
	.width = 4000,
	.height = 3000,
	.hts = 7872,
	.vts = 3695,
	.pixel_rate = 875520000,
	.link_freq = 842400000,
	.chip_id_reg = 0x0016,
	.chip_id = 0x0586,
};

static const struct raphael_sensor_desc raphael_s5k3m5_desc = {
	.name = "s5k3m5",
	.code = MEDIA_BUS_FMT_SGRBG10_1X10,
	.width = 4032,
	.height = 3024,
	.hts = 4896,
	.vts = 3272,
	.pixel_rate = 480000000,
	.link_freq = 723200000,
	.chip_id_reg = 0x0000,
	.chip_id = 0x30d5,
};

static const struct raphael_sensor_desc raphael_s5k3t2_desc = {
	.name = "s5k3t2",
	.code = MEDIA_BUS_FMT_SGRBG10_1X10,
	.width = 2592,
	.height = 1940,
	.hts = 5440,
	.vts = 4148,
	.pixel_rate = 680000000,
	.link_freq = 680000000,
	.chip_id_reg = 0x0000,
	.chip_id = 0x3102,
};

static const struct raphael_sensor_desc raphael_s5k3l6_desc = {
	.name = "s5k3l6",
	.code = MEDIA_BUS_FMT_SGRBG10_1X10,
	.width = 4208,
	.height = 3120,
	.hts = 4896,
	.vts = 3260,
	.pixel_rate = 480000000,
	.link_freq = 599040000,
	.chip_id_reg = 0x0000,
	.chip_id = 0x30c6,
};

struct raphael_camx_sensor {
	struct v4l2_subdev sd;
	struct media_pad pad;
	struct v4l2_ctrl_handler controls;
	struct v4l2_mbus_config_mipi_csi2 bus;
	const struct raphael_sensor_desc *desc;
	struct camx_sensor_mode mode;
	s64 link_freq_menu[1];

	struct regmap *regmap;
	struct clk *xclk;
	struct gpio_desc *reset;
	struct regulator *supplies[RAPHAEL_NUM_SUPPLIES];

	enum camx_sensor_state state;
	struct camx_sensor_write stream_on[RAPHAEL_MAX_STREAM_WRITES];
	struct camx_sensor_write stream_off[RAPHAEL_MAX_STREAM_WRITES];
	u16 stream_on_count;
	u16 stream_off_count;
	u8 stream_commands;
};

static inline struct raphael_camx_sensor *to_raphael_sensor(struct v4l2_subdev *sd)
{
	return container_of(sd, struct raphael_camx_sensor, sd);
}

static int raphael_write_entries(struct regmap *regmap,
				 const struct camx_sensor_write *writes,
				 unsigned int count)
{
	int ret = 0;

	for (unsigned int i = 0; i < count; i++) {
		u16 addr = be16_to_cpu(writes[i].addr);
		u16 val = be16_to_cpu(writes[i].value);
		u16 delay_us = be16_to_cpu(writes[i].delay_us);
		u32 reg = writes[i].value_size == 2 ? CCI_REG16(addr) : CCI_REG8(addr);

		ret = cci_write(regmap, reg, val, NULL);
		if (ret)
			return ret;
		if (delay_us)
			fsleep(delay_us);
	}
	return 0;
}

static void raphael_power_down_rails(struct raphael_camx_sensor *sensor, unsigned int enabled)
{
	gpiod_set_value_cansleep(sensor->reset, 1);
	fsleep(USEC_PER_MSEC);
	clk_disable_unprepare(sensor->xclk);
	fsleep(USEC_PER_MSEC);

	while (enabled) {
		enabled--;
		if (sensor->supplies[enabled])
			regulator_disable(sensor->supplies[enabled]);
	}
}

static int raphael_power_off(struct device *dev)
{
	struct raphael_camx_sensor *sensor = to_raphael_sensor(dev_get_drvdata(dev));

	raphael_power_down_rails(sensor, RAPHAEL_NUM_SUPPLIES);
	return 0;
}

static int raphael_power_on(struct device *dev)
{
	struct raphael_camx_sensor *sensor = to_raphael_sensor(dev_get_drvdata(dev));
	unsigned int i;
	int ret;

	for (i = 0; i < RAPHAEL_NUM_SUPPLIES; i++) {
		if (!sensor->supplies[i])
			continue;
		ret = regulator_enable(sensor->supplies[i]);
		if (ret) {
			while (i--)
				if (sensor->supplies[i])
					regulator_disable(sensor->supplies[i]);
			return ret;
		}
		fsleep(500);
	}

	ret = clk_prepare_enable(sensor->xclk);
	if (ret) {
		for (i = RAPHAEL_NUM_SUPPLIES; i > 0; i--)
			if (sensor->supplies[i - 1])
				regulator_disable(sensor->supplies[i - 1]);
		return ret;
	}
	fsleep(USEC_PER_MSEC);

	ret = gpiod_set_value_cansleep(sensor->reset, 0);
	if (ret) {
		raphael_power_down_rails(sensor, RAPHAEL_NUM_SUPPLIES);
		return ret;
	}
	fsleep(2 * USEC_PER_MSEC);
	return 0;
}

int raphael_camx_acquire(struct v4l2_subdev *sd)
{
	struct raphael_camx_sensor *sensor = to_raphael_sensor(sd);
	int ret;

	guard(mutex)(sd->state_lock);
	if (sensor->state != CAMX_SENSOR_IDLE || v4l2_subdev_is_streaming(sd))
		return -EBUSY;
	ret = pm_runtime_resume_and_get(sd->dev);
	if (ret)
		return ret;
	sensor->state = CAMX_SENSOR_LEASED;
	return 0;
}

void raphael_camx_release(struct v4l2_subdev *sd)
{
	struct raphael_camx_sensor *sensor = to_raphael_sensor(sd);

	guard(mutex)(sd->state_lock);
	if (sensor->state == CAMX_SENSOR_STREAMING && sensor->stream_off_count)
		raphael_write_entries(sensor->regmap, sensor->stream_off,
				      sensor->stream_off_count);
	sensor->stream_commands = 0;
	sensor->stream_on_count = 0;
	sensor->stream_off_count = 0;
	sensor->state = CAMX_SENSOR_IDLE;
	pm_runtime_put_sync_suspend(sd->dev);
}

int raphael_camx_identify(struct v4l2_subdev *sd, u32 reg, u32 expected)
{
	struct raphael_camx_sensor *sensor = to_raphael_sensor(sd);
	u64 id;
	int ret;

	ret = cci_read(sensor->regmap, CCI_REG16(reg), &id, NULL);
	if (ret)
		return ret;
	return id == expected ? 0 : -ENODEV;
}

bool raphael_camx_mode_ready(struct v4l2_subdev *sd)
{
	guard(mutex)(sd->state_lock);
	return to_raphael_sensor(sd)->state >= CAMX_SENSOR_CONFIGURED;
}

int raphael_camx_configure(struct v4l2_subdev *sd, enum camx_sensor_config config,
			   const struct camx_sensor_sequence *seq)
{
	struct raphael_camx_sensor *sensor = to_raphael_sensor(sd);
	int ret;

	guard(mutex)(sd->state_lock);
	if (sensor->state == CAMX_SENSOR_IDLE)
		return -EACCES;
	if (sensor->state == CAMX_SENSOR_STREAMING)
		return -EBUSY;

	switch (config) {
	case CAMX_SENSOR_CONFIG_INIT:
	case CAMX_SENSOR_CONFIG_MODE:
		if (config == CAMX_SENSOR_CONFIG_MODE &&
		    sensor->state < CAMX_SENSOR_INITIALIZED)
			return -EPIPE;
		sensor->state = CAMX_SENSOR_LEASED;
		ret = raphael_write_entries(sensor->regmap, seq->writes, seq->count);
		if (ret)
			return ret;
		sensor->state = config == CAMX_SENSOR_CONFIG_INIT ?
				CAMX_SENSOR_INITIALIZED : CAMX_SENSOR_CONFIGURED;
		return 0;
	case CAMX_SENSOR_CONFIG_STREAM_ON:
		if (!seq->count || seq->count > RAPHAEL_MAX_STREAM_WRITES)
			return -EINVAL;
		memcpy(sensor->stream_on, seq->writes,
		       seq->count * sizeof(seq->writes[0]));
		sensor->stream_on_count = seq->count;
		sensor->stream_commands |= BIT(config);
		return 0;
	case CAMX_SENSOR_CONFIG_STREAM_OFF:
		if (!seq->count || seq->count > RAPHAEL_MAX_STREAM_WRITES)
			return -EINVAL;
		memcpy(sensor->stream_off, seq->writes,
		       seq->count * sizeof(seq->writes[0]));
		sensor->stream_off_count = seq->count;
		sensor->stream_commands |= BIT(config);
		return 0;
	default:
		return -EOPNOTSUPP;
	}
}

int raphael_camx_set_stream(struct v4l2_subdev *sd, bool enable)
{
	const u8 ready = BIT(CAMX_SENSOR_CONFIG_STREAM_ON) |
			 BIT(CAMX_SENSOR_CONFIG_STREAM_OFF);
	struct raphael_camx_sensor *sensor = to_raphael_sensor(sd);
	int ret;

	guard(mutex)(sd->state_lock);
	if (enable) {
		if (sensor->state != CAMX_SENSOR_CONFIGURED ||
		    sensor->stream_commands != ready)
			return -EINVAL;
		ret = raphael_write_entries(sensor->regmap, sensor->stream_on,
					    sensor->stream_on_count);
	} else {
		if (sensor->state != CAMX_SENSOR_STREAMING)
			return -EINVAL;
		ret = raphael_write_entries(sensor->regmap, sensor->stream_off,
					    sensor->stream_off_count);
	}
	if (!ret)
		sensor->state = enable ? CAMX_SENSOR_STREAMING : CAMX_SENSOR_CONFIGURED;
	return ret;
}

int raphael_camx_apply(struct v4l2_subdev *sd, const struct camx_sensor_update *update)
{
	struct raphael_camx_sensor *sensor = to_raphael_sensor(sd);

	guard(mutex)(sd->state_lock);
	if (sensor->state < CAMX_SENSOR_CONFIGURED)
		return -EPIPE;
	return raphael_write_entries(sensor->regmap, update->writes, update->count);
}

static int raphael_init_state(struct v4l2_subdev *sd, struct v4l2_subdev_state *state)
{
	struct raphael_camx_sensor *sensor = to_raphael_sensor(sd);

	camx_sensor_set_pad_mode(state, &sensor->mode, sensor->desc->code);
	return 0;
}

static int raphael_enum_mbus_code(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				  struct v4l2_subdev_mbus_code_enum *code)
{
	if (code->index)
		return -EINVAL;
	code->code = to_raphael_sensor(sd)->desc->code;
	return 0;
}

static int raphael_enum_frame_size(struct v4l2_subdev *sd, struct v4l2_subdev_state *state,
				   struct v4l2_subdev_frame_size_enum *size)
{
	const struct raphael_sensor_desc *desc = to_raphael_sensor(sd)->desc;

	if (size->index || size->code != desc->code)
		return -EINVAL;
	size->min_width = desc->width;
	size->max_width = desc->width;
	size->min_height = desc->height;
	size->max_height = desc->height;
	return 0;
}

static int raphael_get_mbus_config(struct v4l2_subdev *sd, unsigned int pad,
				   struct v4l2_mbus_config *config)
{
	struct raphael_camx_sensor *sensor = to_raphael_sensor(sd);

	if (pad)
		return -EINVAL;
	config->type = V4L2_MBUS_CSI2_DPHY;
	config->bus.mipi_csi2 = sensor->bus;
	config->link_freq = sensor->link_freq_menu[0];
	return 0;
}

static int raphael_get_frame_desc(struct v4l2_subdev *sd, unsigned int pad,
				  struct v4l2_mbus_frame_desc *fd)
{
	if (pad)
		return -EINVAL;
	fd->type = V4L2_MBUS_FRAME_DESC_TYPE_CSI2;
	fd->num_entries = 1;
	fd->entry[0] = (struct v4l2_mbus_frame_desc_entry) {
		.pixelcode = to_raphael_sensor(sd)->desc->code,
		.bus.csi2.dt = MIPI_CSI2_DT_RAW10,
	};
	return 0;
}

static const struct v4l2_subdev_pad_ops raphael_pad_ops = {
	.enum_mbus_code = raphael_enum_mbus_code,
	.enum_frame_size = raphael_enum_frame_size,
	.get_fmt = v4l2_subdev_get_fmt,
	.get_frame_interval = v4l2_subdev_get_frame_interval,
	.get_mbus_config = raphael_get_mbus_config,
	.get_frame_desc = raphael_get_frame_desc,
};

static const struct v4l2_subdev_ops raphael_sensor_ops = {
	.pad = &raphael_pad_ops,
};

static const struct v4l2_subdev_internal_ops raphael_internal_ops = {
	.init_state = raphael_init_state,
};

static int raphael_parse_endpoint(struct raphael_camx_sensor *sensor)
{
	struct v4l2_fwnode_endpoint cfg = { .bus_type = V4L2_MBUS_CSI2_DPHY };
	struct device *dev = sensor->sd.dev;
	struct fwnode_handle *ep __free(fwnode_handle) =
		fwnode_graph_get_next_endpoint(dev_fwnode(dev), NULL);
	int ret;

	if (!ep)
		return -EINVAL;
	ret = v4l2_fwnode_endpoint_alloc_parse(ep, &cfg);
	if (ret)
		return ret;
	if (cfg.bus.mipi_csi2.num_data_lanes != 4)
		ret = -EINVAL;
	else
		sensor->bus = cfg.bus.mipi_csi2;
	v4l2_fwnode_endpoint_free(&cfg);
	return ret;
}

static int raphael_get_resources(struct raphael_camx_sensor *sensor)
{
	struct device *dev = sensor->sd.dev;
	unsigned int i;

	sensor->xclk = devm_v4l2_sensor_clk_get(dev, NULL);
	if (IS_ERR(sensor->xclk))
		return PTR_ERR(sensor->xclk);

	for (i = 0; i < RAPHAEL_NUM_SUPPLIES; i++) {
		sensor->supplies[i] = devm_regulator_get_optional(dev, raphael_supply_names[i]);
		if (IS_ERR(sensor->supplies[i])) {
			if (PTR_ERR(sensor->supplies[i]) == -ENODEV)
				sensor->supplies[i] = NULL;
			else
				return PTR_ERR(sensor->supplies[i]);
		}
	}

	sensor->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	return PTR_ERR_OR_ZERO(sensor->reset);
}

static int raphael_sensor_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct v4l2_fwnode_device_properties props;
	struct raphael_camx_sensor *sensor;
	struct v4l2_subdev *sd;
	struct v4l2_ctrl *freq;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->desc = device_get_match_data(dev);
	if (!sensor->desc)
		return -EINVAL;

	sensor->mode = (struct camx_sensor_mode) {
		.width = sensor->desc->width,
		.height = sensor->desc->height,
		.crop = { 0, 0, sensor->desc->width, sensor->desc->height },
		.hts = sensor->desc->hts,
		.vts = sensor->desc->vts,
		.vts_min = sensor->desc->vts,
		.pixel_rate = sensor->desc->pixel_rate,
	};
	sensor->link_freq_menu[0] = sensor->desc->link_freq;

	sd = &sensor->sd;
	v4l2_i2c_subdev_init(sd, client, &raphael_sensor_ops);
	sensor->regmap = devm_cci_regmap_init_i2c(client, 16);
	if (IS_ERR(sensor->regmap))
		return PTR_ERR(sensor->regmap);

	ret = raphael_parse_endpoint(sensor);
	if (ret)
		return dev_err_probe(dev, ret, "invalid camera endpoint\n");
	ret = v4l2_fwnode_device_parse(dev, &props);
	if (ret)
		return ret;
	ret = raphael_get_resources(sensor);
	if (ret)
		return dev_err_probe(dev, ret, "failed to acquire sensor resources\n");

	v4l2_ctrl_handler_init(&sensor->controls, 4);
	v4l2_ctrl_new_fwnode_properties(&sensor->controls, NULL, &props);
	freq = v4l2_ctrl_new_int_menu(&sensor->controls, NULL, V4L2_CID_LINK_FREQ,
				      0, 0, sensor->link_freq_menu);
	v4l2_ctrl_new_std(&sensor->controls, NULL, V4L2_CID_PIXEL_RATE,
			  sensor->desc->pixel_rate, sensor->desc->pixel_rate, 1,
			  sensor->desc->pixel_rate);
	if (sensor->controls.error) {
		ret = sensor->controls.error;
		goto free_controls;
	}
	freq->flags |= V4L2_CTRL_FLAG_READ_ONLY;
	sd->ctrl_handler = &sensor->controls;
	sd->state_lock = sensor->controls.lock;
	sd->internal_ops = &raphael_internal_ops;
	sd->flags |= V4L2_SUBDEV_FL_HAS_DEVNODE;
	sd->entity.function = MEDIA_ENT_F_CAM_SENSOR;
	sensor->pad.flags = MEDIA_PAD_FL_SOURCE;

	ret = media_entity_pads_init(&sd->entity, 1, &sensor->pad);
	if (ret)
		goto free_controls;
	ret = v4l2_subdev_init_finalize(sd);
	if (ret)
		goto cleanup_entity;

	pm_runtime_set_suspended(dev);
	pm_runtime_enable(dev);

	ret = v4l2_async_register_subdev_sensor(sd);
	if (!ret)
		return 0;

	pm_runtime_disable(dev);
	v4l2_subdev_cleanup(sd);
cleanup_entity:
	media_entity_cleanup(&sd->entity);
free_controls:
	v4l2_ctrl_handler_free(&sensor->controls);
	return ret;
}

static void raphael_sensor_remove(struct i2c_client *client)
{
	struct v4l2_subdev *sd = i2c_get_clientdata(client);

	v4l2_async_unregister_subdev(sd);
	pm_runtime_disable(sd->dev);
	if (!pm_runtime_status_suspended(sd->dev)) {
		raphael_power_off(sd->dev);
		pm_runtime_set_suspended(sd->dev);
	}
	v4l2_subdev_cleanup(sd);
	media_entity_cleanup(&sd->entity);
	v4l2_ctrl_handler_free(sd->ctrl_handler);
}

static DEFINE_RUNTIME_DEV_PM_OPS(raphael_pm_ops, raphael_power_off, raphael_power_on, NULL);

static const struct of_device_id raphael_sensor_of_match[] = {
	{ .compatible = "xiaomi,raphael-imx586", .data = &raphael_imx586_desc },
	{ .compatible = "xiaomi,raphael-s5k3m5", .data = &raphael_s5k3m5_desc },
	{ .compatible = "xiaomi,raphael-s5k3t2", .data = &raphael_s5k3t2_desc },
	{ .compatible = "xiaomi,raphael-s5k3l6", .data = &raphael_s5k3l6_desc },
	{ }
};
MODULE_DEVICE_TABLE(of, raphael_sensor_of_match);

static struct i2c_driver raphael_sensor_driver = {
	.driver = {
		.name = "raphael-camx-sensor",
		.of_match_table = raphael_sensor_of_match,
		.pm = pm_ptr(&raphael_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = raphael_sensor_probe,
	.remove = raphael_sensor_remove,
};
module_i2c_driver(raphael_sensor_driver);

MODULE_DESCRIPTION("Xiaomi raphael sequence-driven CamX camera sensor driver");
MODULE_LICENSE("GPL");
