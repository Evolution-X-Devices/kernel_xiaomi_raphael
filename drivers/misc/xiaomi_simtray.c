// SPDX-License-Identifier: GPL-2.0-only
/*
 * Xiaomi SIM tray status driver for Redmi K20 Pro / Mi 9T Pro (raphael)
 *
 * Exposes /sys/devices/platform/soc/soc:simtray/status matching the 4.14
 * vendor sysfs interface read by Android userspace.
 */

#include <linux/device.h>
#include <linux/gpio/consumer.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/sysfs.h>

struct simtray_data {
	struct gpio_desc *status_gpiod;
};

static ssize_t status_show(struct device *dev, struct device_attribute *attr,
			   char *buf)
{
	struct simtray_data *data = dev_get_drvdata(dev);
	int val;

	val = gpiod_get_value_cansleep(data->status_gpiod);
	if (val < 0)
		return val;

	return sysfs_emit(buf, "%d\n", val);
}
static DEVICE_ATTR_RO(status);

static struct attribute *simtray_attrs[] = {
	&dev_attr_status.attr,
	NULL,
};
ATTRIBUTE_GROUPS(simtray);

static int simtray_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct simtray_data *data;

	data = devm_kzalloc(dev, sizeof(*data), GFP_KERNEL);
	if (!data)
		return -ENOMEM;

	/* Matches both status-gpios and 4.14's status-gpio property */
	data->status_gpiod = devm_gpiod_get(dev, "status", GPIOD_IN);
	if (IS_ERR(data->status_gpiod))
		return dev_err_probe(dev, PTR_ERR(data->status_gpiod),
				     "failed to request simtray status GPIO\n");

	platform_set_drvdata(pdev, data);
	return 0;
}

static const struct of_device_id simtray_of_match[] = {
	{ .compatible = "xiaomi,simtray-status" },
	{ }
};
MODULE_DEVICE_TABLE(of, simtray_of_match);

static struct platform_driver simtray_status_driver = {
	.probe = simtray_probe,
	.driver = {
		.name = "simtray-status",
		.of_match_table = simtray_of_match,
		.dev_groups = simtray_groups,
	},
};
module_platform_driver(simtray_status_driver);

MODULE_AUTHOR("Tao Jun <taojun@xiaomi.com>");
MODULE_DESCRIPTION("Xiaomi SIM tray status driver");
MODULE_LICENSE("GPL");
