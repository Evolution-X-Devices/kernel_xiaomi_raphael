// SPDX-License-Identifier: GPL-2.0-only
/*
 * Screen-off gestures of the GT9886 on the Redmi K20 Pro / Mi 9T Pro
 *
 * The firmware reports double taps, single taps and presses on the
 * fingerprint area while it is in gesture mode. Android's sensor HAL enables
 * them and waits for them in sysfs, as with the 4.14 driver.
 *
 * Copyright (C) 2021 XiaoMi, Inc.
 */

#include <linux/completion.h>
#include <linux/input/mt.h>
#include <linux/kobject.h>
#include <linux/of.h>
#include <linux/pm_wakeup.h>
#include <linux/sysfs.h>
#include <linux/workqueue.h>
#include <drm/msm_dpu.h>
#include <drm/panel-samsung-ea8076.h>
#include "goodix_ts_core.h"

#define RAPHAEL_REG_GESTURE_DATA	0x4100
#define RAPHAEL_REG_GESTURE_CMD		0x6f68
#define RAPHAEL_GESTURE_CMD		0x08
#define RAPHAEL_GESTURE_LEN		37

#define RAPHAEL_GESTURE_FOD		BIT(3)
#define RAPHAEL_CODE_FOD_DOWN		0x46
#define RAPHAEL_CODE_SINGLE_TAP		0x4c
#define RAPHAEL_CODE_DOUBLE_TAP		0xcc
#define RAPHAEL_CODE_UP			0xff

#define RAPHAEL_WAKEUP_MS		500
/* The controller finds a resting finger again after its reset by then. */
#define RAPHAEL_FINGER_MS		300

enum raphael_gesture {
	RAPHAEL_UDFPS,
	RAPHAEL_SINGLE_TAP,
	RAPHAEL_DOUBLE_TAP,
	RAPHAEL_GESTURES,
};

struct goodix_raphael {
	struct goodix_ts_core *core;
	struct goodix_ext_module module;
	struct notifier_block panel_nb;
	struct work_struct work;
	struct delayed_work finger_work;
	struct completion resumed;
	bool enabled[RAPHAEL_GESTURES];
	bool pressed[RAPHAEL_GESTURES];
	bool screen_off;
	bool changed;
	bool asleep;
	bool irq_wake;
	unsigned long finger;
	unsigned int fod_status;
};

static struct goodix_raphael *raphael;
static struct kobject *raphael_touchpanel;

static bool raphael_wants_gestures(void)
{
	return raphael->enabled[RAPHAEL_UDFPS] || raphael->enabled[RAPHAEL_SINGLE_TAP] ||
	       raphael->enabled[RAPHAEL_DOUBLE_TAP];
}

static int raphael_enter_gesture_mode(void)
{
	struct goodix_ts_device *ts_dev = raphael->core->ts_dev;
	bool fod = raphael->enabled[RAPHAEL_UDFPS] || raphael->enabled[RAPHAEL_SINGLE_TAP];
	u8 cmd[3] = { RAPHAEL_GESTURE_CMD };

	/* Bit 0 turns double tap on, bit 1 turns the fingerprint area off. */
	cmd[1] = (fod ? 0 : BIT(1)) | (raphael->enabled[RAPHAEL_DOUBLE_TAP] ? BIT(0) : 0);
	cmd[2] = 0 - cmd[0] - cmd[1];

	return ts_dev->hw_ops->write(ts_dev, RAPHAEL_REG_GESTURE_CMD, cmd, sizeof(cmd));
}

static void raphael_notify(enum raphael_gesture gesture)
{
	static const char * const names[] = {
		[RAPHAEL_UDFPS] = "udfps_pressed",
		[RAPHAEL_SINGLE_TAP] = "single_tap_pressed",
		[RAPHAEL_DOUBLE_TAP] = "double_tap_pressed",
	};

	WRITE_ONCE(raphael->pressed[gesture], true);
	sysfs_notify(&raphael->core->pdev->dev.kobj, NULL, names[gesture]);
}

static void raphael_finger_down(u16 x, u16 y)
{
	struct input_dev *input = raphael->core->input_dev;

	set_bit(0, &raphael->finger);
	input_mt_slot(input, 0);
	input_mt_report_slot_state(input, MT_TOOL_FINGER, true);
	input_report_key(input, BTN_TOUCH, 1);
	input_report_abs(input, ABS_MT_POSITION_X, x);
	input_report_abs(input, ABS_MT_POSITION_Y, y);
	input_sync(input);
}

static void raphael_finger_up(void)
{
	struct input_dev *input = raphael->core->input_dev;

	if (!test_and_clear_bit(0, &raphael->finger))
		return;

	input_mt_slot(input, 0);
	input_mt_report_slot_state(input, MT_TOOL_FINGER, false);
	input_report_key(input, BTN_TOUCH, 0);
	input_sync(input);
}

static void raphael_finger_work(struct work_struct *work)
{
	raphael_finger_up();
}

static int raphael_irq_event(struct goodix_ts_core *core, struct goodix_ext_module *module)
{
	struct goodix_ts_device *ts_dev = core->ts_dev;
	u8 data[RAPHAEL_GESTURE_LEN], clear = 0;
	int ret;

	if (!atomic_read(&core->suspended))
		return EVT_CONTINUE;

	pm_wakeup_event(&core->pdev->dev, RAPHAEL_WAKEUP_MS);
	if (!wait_for_completion_timeout(&raphael->resumed, msecs_to_jiffies(500)))
		return EVT_CANCEL_IRQEVT;

	ret = ts_dev->hw_ops->read_trans(ts_dev, RAPHAEL_REG_GESTURE_DATA, data, sizeof(data));
	if (ret < 0 || !(data[0] & GOODIX_GESTURE_EVENT) || checksum_u8(data, sizeof(data))) {
		if (raphael_enter_gesture_mode())
			ts_err("failed to restore gesture mode");
		goto clear;
	}

	if (data[2] == RAPHAEL_CODE_DOUBLE_TAP) {
		if (raphael->enabled[RAPHAEL_DOUBLE_TAP])
			raphael_notify(RAPHAEL_DOUBLE_TAP);
	} else if (data[0] & RAPHAEL_GESTURE_FOD) {
		switch (data[2]) {
		case RAPHAEL_CODE_FOD_DOWN:
			if (!raphael->enabled[RAPHAEL_UDFPS])
				break;
			raphael_finger_down(get_unaligned_le16(&data[4]),
					    get_unaligned_le16(&data[6]));
			raphael_notify(RAPHAEL_UDFPS);
			break;
		case RAPHAEL_CODE_SINGLE_TAP:
			if (raphael->enabled[RAPHAEL_SINGLE_TAP])
				raphael_notify(RAPHAEL_SINGLE_TAP);
			break;
		case RAPHAEL_CODE_UP:
			raphael_finger_up();
			break;
		}
	}

clear:
	ts_dev->hw_ops->write_trans(ts_dev, RAPHAEL_REG_GESTURE_DATA, &clear, 1);
	return EVT_CANCEL_IRQEVT;
}

static int raphael_before_suspend(struct goodix_ts_core *core, struct goodix_ext_module *module)
{
	if (!raphael_wants_gestures())
		return EVT_CONTINUE;

	if (raphael_enter_gesture_mode()) {
		ts_err("failed to enter gesture mode");
		return EVT_CONTINUE;
	}
	atomic_set(&core->suspended, 1);
	return EVT_CANCEL_SUSPEND;
}

static const struct goodix_ext_module_funcs raphael_funcs = {
	.irq_event = raphael_irq_event,
	.before_suspend = raphael_before_suspend,
};

/* Gestures changed with the screen off. The controller has to wake up first. */
static void raphael_update_gestures(struct goodix_ts_core *core)
{
	struct goodix_ts_device *ts_dev = core->ts_dev;

	goodix_ts_irq_enable(core, false);
	if (core->pinctrl)
		pinctrl_select_state(core->pinctrl, core->pin_sta_active);
	ts_dev->hw_ops->resume(ts_dev);
	if (raphael_wants_gestures() && !raphael_enter_gesture_mode())
		goodix_ts_irq_enable(core, true);
	else
		ts_dev->hw_ops->suspend(ts_dev);
}

static void raphael_work(struct work_struct *work)
{
	struct goodix_ts_core *core = raphael->core;
	bool changed = xchg(&raphael->changed, false);
	bool off = READ_ONCE(raphael->screen_off);

	if (off && !raphael->asleep) {
		goodix_ts_suspend(core);
		raphael->asleep = true;
	} else if (!off && raphael->asleep) {
		goodix_ts_resume(core);
		raphael->asleep = false;
		memset(raphael->pressed, 0, sizeof(raphael->pressed));
		if (test_bit(0, &raphael->finger))
			schedule_delayed_work(&raphael->finger_work,
					      msecs_to_jiffies(RAPHAEL_FINGER_MS));
	} else if (off && changed) {
		raphael_update_gestures(core);
	}
}

static int raphael_panel_notify(struct notifier_block *nb, unsigned long state, void *data)
{
	WRITE_ONCE(raphael->screen_off, state != MSM_DPU_PANEL_ON);
	queue_work(system_highpri_wq, &raphael->work);
	return NOTIFY_OK;
}

/* A finger that is still down after a gesture must not look like a new one. */
bool goodix_raphael_keep_finger(void)
{
	return raphael && test_bit(0, &raphael->finger);
}

void goodix_raphael_touch(const struct goodix_touch_data *touch)
{
	if (!raphael || !test_bit(0, &raphael->finger))
		return;

	cancel_delayed_work(&raphael->finger_work);
	/* From here on the normal reports also release the slot. */
	if (touch->coords[0].status == TS_TOUCH)
		clear_bit(0, &raphael->finger);
	else
		raphael_finger_up();
}

bool goodix_raphael_pm(bool suspend)
{
	if (!raphael)
		return false;

	if (suspend) {
		reinit_completion(&raphael->resumed);
		if (raphael->asleep && raphael_wants_gestures() &&
		    device_may_wakeup(&raphael->core->pdev->dev))
			raphael->irq_wake = !enable_irq_wake(raphael->core->irq);
	} else {
		if (raphael->irq_wake)
			disable_irq_wake(raphael->core->irq);
		raphael->irq_wake = false;
		complete_all(&raphael->resumed);
	}
	return true;
}

static ssize_t raphael_enable(enum raphael_gesture gesture, const char *buf, size_t count)
{
	bool enable;
	int ret;

	ret = kstrtobool(buf, &enable);
	if (ret)
		return ret;

	if (xchg(&raphael->enabled[gesture], enable) != enable) {
		WRITE_ONCE(raphael->changed, true);
		queue_work(system_highpri_wq, &raphael->work);
	}
	return count;
}

#define RAPHAEL_GESTURE_ATTRS(_name, _gesture)						\
static ssize_t _name##_pressed_show(struct device *dev,					\
				    struct device_attribute *attr, char *buf)		\
{											\
	return sysfs_emit(buf, "%u\n", READ_ONCE(raphael->pressed[_gesture]));		\
}											\
static DEVICE_ATTR(_name##_pressed, 0440, _name##_pressed_show, NULL);			\
static ssize_t _name##_enabled_show(struct device *dev,					\
				    struct device_attribute *attr, char *buf)		\
{											\
	return sysfs_emit(buf, "%u\n", READ_ONCE(raphael->enabled[_gesture]));		\
}											\
static ssize_t _name##_enabled_store(struct device *dev,				\
				     struct device_attribute *attr,			\
				     const char *buf, size_t count)			\
{											\
	return raphael_enable(_gesture, buf, count);					\
}											\
static DEVICE_ATTR(_name##_enabled, 0664, _name##_enabled_show, _name##_enabled_store)

RAPHAEL_GESTURE_ATTRS(udfps, RAPHAEL_UDFPS);
RAPHAEL_GESTURE_ATTRS(single_tap, RAPHAEL_SINGLE_TAP);
RAPHAEL_GESTURE_ATTRS(double_tap, RAPHAEL_DOUBLE_TAP);

static struct attribute *raphael_attrs[] = {
	&dev_attr_udfps_pressed.attr,
	&dev_attr_udfps_enabled.attr,
	&dev_attr_single_tap_pressed.attr,
	&dev_attr_single_tap_enabled.attr,
	&dev_attr_double_tap_pressed.attr,
	&dev_attr_double_tap_enabled.attr,
	NULL,
};

static const struct attribute_group raphael_group = {
	.attrs = raphael_attrs,
};

/* /sys/touchpanel, the Lineage style interface of the 4.14 tree. */
static ssize_t double_tap_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(raphael->enabled[RAPHAEL_DOUBLE_TAP]));
}

static ssize_t double_tap_store(struct kobject *kobj, struct kobj_attribute *attr,
				const char *buf, size_t count)
{
	return raphael_enable(RAPHAEL_DOUBLE_TAP, buf, count);
}

static ssize_t fod_status_show(struct kobject *kobj, struct kobj_attribute *attr, char *buf)
{
	return sysfs_emit(buf, "%u\n", READ_ONCE(raphael->fod_status));
}

/* The HAL mirrors fod_ui here. Only the dropped BTN_INFO key depended on it. */
static ssize_t fod_status_store(struct kobject *kobj, struct kobj_attribute *attr,
				const char *buf, size_t count)
{
	int ret = kstrtouint(buf, 10, &raphael->fod_status);

	return ret ?: count;
}

static struct kobj_attribute raphael_double_tap_attr = __ATTR_RW(double_tap);
static struct kobj_attribute raphael_fod_status_attr = __ATTR_RW(fod_status);

static const struct attribute *raphael_touchpanel_attrs[] = {
	&raphael_double_tap_attr.attr,
	&raphael_fod_status_attr.attr,
	NULL,
};

/* Called once the input device and the interrupt exist. */
int goodix_raphael_init(struct goodix_ts_core *core)
{
	struct goodix_raphael *ctx;
	int ret;

	if (raphael || !of_machine_is_compatible("xiaomi,raphael"))
		return 0;

	ctx = kzalloc_obj(*ctx);
	if (!ctx)
		return -ENOMEM;

	ctx->core = core;
	INIT_WORK(&ctx->work, raphael_work);
	INIT_DELAYED_WORK(&ctx->finger_work, raphael_finger_work);
	init_completion(&ctx->resumed);
	complete_all(&ctx->resumed);
	ctx->module.name = "raphael_gesture";
	ctx->module.priority = EXTMOD_PRIO_GESTURE;
	ctx->module.funcs = &raphael_funcs;
	ctx->panel_nb.notifier_call = raphael_panel_notify;
	raphael = ctx;

	ret = goodix_register_ext_module(&ctx->module);
	if (ret)
		goto err_free;

	ret = sysfs_create_group(&core->pdev->dev.kobj, &raphael_group);
	if (ret)
		goto err_module;

	raphael_touchpanel = kobject_create_and_add("touchpanel", NULL);
	if (!raphael_touchpanel ||
	    sysfs_create_files(raphael_touchpanel, raphael_touchpanel_attrs))
		ts_err("failed to create /sys/touchpanel");

	device_init_wakeup(&core->pdev->dev, true);
	ret = ea8076_register_notifier(&ctx->panel_nb);
	if (ret)
		ts_err("failed to follow the panel: %d", ret);
	return 0;

err_module:
	flush_work(&ctx->module.work);
	goodix_unregister_ext_module(&ctx->module);
err_free:
	raphael = NULL;
	kfree(ctx);
	return ret;
}

void goodix_raphael_exit(struct goodix_ts_core *core)
{
	struct goodix_raphael *ctx = raphael;

	if (!ctx)
		return;

	ea8076_unregister_notifier(&ctx->panel_nb);
	device_init_wakeup(&core->pdev->dev, false);
	kobject_put(raphael_touchpanel);
	raphael_touchpanel = NULL;
	sysfs_remove_group(&core->pdev->dev.kobj, &raphael_group);
	flush_work(&ctx->module.work);
	goodix_unregister_ext_module(&ctx->module);
	cancel_work_sync(&ctx->work);
	cancel_delayed_work_sync(&ctx->finger_work);
	raphael = NULL;
	kfree(ctx);
}
