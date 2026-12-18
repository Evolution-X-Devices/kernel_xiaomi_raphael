// SPDX-License-Identifier: GPL-2.0-only
/*
 * The thermal_message files of Xiaomi's 4.14 kernels
 *
 * mi_thermald picks its profile and limits the CPUs through them, and the
 * ROM's thermal profiles select the profile in sconfig.  Most of the files
 * only pass a value from one process to another.
 */

#include <linux/cleanup.h>
#include <linux/cpufreq.h>
#include <linux/cpumask.h>
#include <linux/device.h>
#include <linux/err.h>
#include <linux/init.h>
#include <linux/kstrtox.h>
#include <linux/mutex.h>
#include <linux/notifier.h>
#include <linux/of.h>
#include <linux/pm_qos.h>
#include <linux/sysfs.h>

#include <drm/msm_dpu.h>
#include <drm/panel-samsung-ea8076.h>

#include "thermal_core.h"

static struct device *message_dev;

static int sconfig = 10;
static int temp_state;
static int screen_state = 1;
static char boost[128];
static DEFINE_MUTEX(boost_lock);

/* The limit of each policy, indexed by the CPU that owns it. */
static struct freq_qos_request cpu_limit_reqs[NR_CPUS];
static DEFINE_MUTEX(cpu_limit_lock);

static ssize_t sconfig_show(struct device *dev, struct device_attribute *attr,
			    char *buf)
{
	return sysfs_emit(buf, "%d\n", READ_ONCE(sconfig));
}

static ssize_t sconfig_store(struct device *dev, struct device_attribute *attr,
			     const char *buf, size_t count)
{
	int ret, val;

	ret = kstrtoint(buf, 10, &val);
	if (ret)
		return ret;

	WRITE_ONCE(sconfig, val);
	return count;
}
static DEVICE_ATTR_RW(sconfig);

static ssize_t temp_state_show(struct device *dev,
			       struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", READ_ONCE(temp_state));
}

static ssize_t temp_state_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	int ret, val;

	ret = kstrtoint(buf, 10, &val);
	if (ret)
		return ret;

	WRITE_ONCE(temp_state, val);
	return count;
}
static DEVICE_ATTR_RW(temp_state);

static ssize_t boost_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	guard(mutex)(&boost_lock);
	return sysfs_emit(buf, "%s", boost);
}

static ssize_t boost_store(struct device *dev, struct device_attribute *attr,
			   const char *buf, size_t count)
{
	guard(mutex)(&boost_lock);
	strscpy(boost, buf);
	return count;
}
static DEVICE_ATTR_RW(boost);

static ssize_t screen_state_show(struct device *dev,
				 struct device_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%d\n", READ_ONCE(screen_state));
}
static DEVICE_ATTR_RO(screen_state);

/* Written as "cpu4 1804800", the highest frequency for the CPU in kHz. */
static ssize_t cpu_limits_store(struct device *dev,
				struct device_attribute *attr,
				const char *buf, size_t count)
{
	struct freq_qos_request *req;
	struct cpufreq_policy *policy;
	unsigned int cpu, max;
	int ret;

	if (sscanf(buf, "cpu%u %u", &cpu, &max) != 2 || cpu >= nr_cpu_ids ||
	    max > FREQ_QOS_MAX_DEFAULT_VALUE)
		return -EINVAL;

	policy = cpufreq_cpu_get(cpu);
	if (!policy)
		return -ENODEV;

	scoped_guard(mutex, &cpu_limit_lock) {
		req = &cpu_limit_reqs[cpumask_first(policy->related_cpus)];
		if (freq_qos_request_active(req))
			ret = freq_qos_update_request(req, max);
		else
			ret = freq_qos_add_request(&policy->constraints, req,
						   FREQ_QOS_MAX, max);
	}
	cpufreq_cpu_put(policy);

	return ret < 0 ? ret : count;
}
static DEVICE_ATTR_WO(cpu_limits);

static struct attribute *thermal_message_attrs[] = {
	&dev_attr_screen_state.attr,
	&dev_attr_sconfig.attr,
	&dev_attr_boost.attr,
	&dev_attr_temp_state.attr,
	&dev_attr_cpu_limits.attr,
	NULL
};
ATTRIBUTE_GROUPS(thermal_message);

static int thermal_message_panel_cb(struct notifier_block *nb,
				    unsigned long state, void *data)
{
	/* Doze counts as whatever came before it, as in the 4.14 kernel. */
	if (state != MSM_DPU_PANEL_ON && state != MSM_DPU_PANEL_OFF)
		return NOTIFY_DONE;

	WRITE_ONCE(screen_state, state == MSM_DPU_PANEL_ON);
	sysfs_notify(&message_dev->kobj, NULL, "screen_state");
	return NOTIFY_OK;
}

static struct notifier_block thermal_message_panel_nb = {
	.notifier_call = thermal_message_panel_cb,
};

static int __init thermal_message_init(void)
{
	if (!of_machine_is_compatible("xiaomi,raphael"))
		return 0;

	message_dev = device_create_with_groups(&thermal_class, NULL, MKDEV(0, 0),
						NULL, thermal_message_groups,
						"thermal_message");
	if (IS_ERR(message_dev))
		return PTR_ERR(message_dev);

	return ea8076_register_notifier(&thermal_message_panel_nb);
}
late_initcall(thermal_message_init);
