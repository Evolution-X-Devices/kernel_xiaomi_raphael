// SPDX-License-Identifier: GPL-2.0-only
/*
 * TI DRV8846 stepper motor driver for the Xiaomi popup camera
 *
 * The ioctls and motion profile follow the 4.14 driver.
 * Copyright (C) 2021 XiaoMi, Inc.
 */

#include <linux/compat.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/hrtimer.h>
#include <linux/miscdevice.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/platform_device.h>
#include <linux/pm.h>
#include <linux/poll.h>
#include <linux/property.h>
#include <linux/pwm.h>
#include <linux/spinlock.h>
#include <linux/uaccess.h>
#include <linux/wait.h>
#include <linux/workqueue.h>

/* Run a little longer on the way home so that it always gets there. */
#define DRV8846_DOWN_EXTRA_MS	5

enum drv8846_state {
	DRV8846_STILL,
	DRV8846_SPEEDUP,
	DRV8846_FULLSTEAM,
	DRV8846_SLOWDOWN,
	DRV8846_UNIFORMSPEED,
};

struct drv8846_run {
	__u32 up;
	__u32 duration_ms;
	__u32 period_ns;
};

#define MOTOR_IOC_SET_AUTORUN		_IOW(0xd3, 0x01, __u8)
#define MOTOR_IOC_SET_MANUALRUN		_IOW(0xd3, 0x02, struct drv8846_run)
#define MOTOR_IOC_GET_REMAIN_TIME	_IOR(0xd3, 0x10, long)
#define MOTOR_IOC_GET_STATE		_IOR(0xd3, 0x11, enum drv8846_state)

struct drv8846 {
	struct device *dev;
	struct miscdevice miscdev;
	struct pwm_device *pwm;
	struct gpio_desc *dir;
	struct gpio_desc *sleep;
	struct gpio_desc *power;
	struct gpio_descs *mode;
	struct fasync_struct *async;
	wait_queue_head_t wait;
	struct hrtimer timer;
	struct work_struct work;

	/* Serialize starting and stopping a motion. */
	struct mutex lock;
	/* Protects the fields below against the timer. */
	spinlock_t state_lock;
	enum drv8846_state state;
	u32 period_ns;
	bool up;
	bool done;

	u32 ramp_up_ns;
	u32 ramp_up_ms;
	u32 high_ns;
	u32 high_ms;
	u32 ramp_down_ns;
	u32 ramp_down_ms;
};

static void drv8846_apply(struct work_struct *work)
{
	struct drv8846 *motor = container_of(work, struct drv8846, work);
	struct pwm_state state;
	u32 period;
	int ret;

	scoped_guard(spinlock_irqsave, &motor->state_lock)
		period = motor->period_ns;

	pwm_init_state(motor->pwm, &state);
	state.enabled = period;
	if (period) {
		state.period = period;
		state.duty_cycle = period / 2;
		gpiod_set_value_cansleep(motor->sleep, 0);
	}
	ret = pwm_apply_might_sleep(motor->pwm, &state);
	if (ret)
		dev_err_ratelimited(motor->dev, "failed to set step rate: %d\n", ret);
	if (period && !ret)
		return;

	gpiod_set_value_cansleep(motor->sleep, 1);
	scoped_guard(spinlock_irqsave, &motor->state_lock)
		motor->done = true;
	kill_fasync(&motor->async, SIGIO, POLL_IN);
	wake_up(&motor->wait);
}

static enum hrtimer_restart drv8846_next(struct hrtimer *timer)
{
	struct drv8846 *motor = container_of(timer, struct drv8846, timer);
	u32 ms = 0;

	guard(spinlock_irqsave)(&motor->state_lock);
	switch (motor->state) {
	case DRV8846_SPEEDUP:
		motor->state = DRV8846_FULLSTEAM;
		motor->period_ns = motor->high_ns;
		ms = motor->high_ms;
		if (!motor->up)
			ms += DRV8846_DOWN_EXTRA_MS;
		break;
	case DRV8846_FULLSTEAM:
		motor->state = DRV8846_SLOWDOWN;
		motor->period_ns = motor->ramp_down_ns;
		ms = motor->ramp_down_ms;
		break;
	default:
		motor->state = DRV8846_STILL;
		motor->period_ns = 0;
		break;
	}
	queue_work(system_highpri_wq, &motor->work);
	if (!ms)
		return HRTIMER_NORESTART;

	hrtimer_forward_now(timer, ms_to_ktime(ms));
	return HRTIMER_RESTART;
}

static void drv8846_halt(struct drv8846 *motor)
{
	lockdep_assert_held(&motor->lock);
	hrtimer_cancel(&motor->timer);
	cancel_work_sync(&motor->work);
}

static void drv8846_start(struct drv8846 *motor, enum drv8846_state state,
			  bool up, u32 period_ns, u32 ms)
{
	guard(mutex)(&motor->lock);
	drv8846_halt(motor);
	gpiod_set_value_cansleep(motor->dir, !up);
	scoped_guard(spinlock_irqsave, &motor->state_lock) {
		motor->state = state;
		motor->up = up;
		motor->period_ns = period_ns;
		motor->done = false;
	}
	queue_work(system_highpri_wq, &motor->work);
	hrtimer_start(&motor->timer, ms_to_ktime(ms), HRTIMER_MODE_REL);
}

static void drv8846_stop(struct drv8846 *motor)
{
	guard(mutex)(&motor->lock);
	drv8846_halt(motor);
	scoped_guard(spinlock_irqsave, &motor->state_lock) {
		if (motor->state == DRV8846_STILL)
			return;
		motor->state = DRV8846_STILL;
		motor->period_ns = 0;
	}
	drv8846_apply(&motor->work);
}

static struct drv8846 *drv8846_from_file(struct file *file)
{
	return container_of(file->private_data, struct drv8846, miscdev);
}

static int drv8846_open(struct inode *inode, struct file *file)
{
	struct drv8846 *motor = drv8846_from_file(file);

	guard(spinlock_irqsave)(&motor->state_lock);
	motor->done = false;
	return 0;
}

static int drv8846_fasync(int fd, struct file *file, int on)
{
	return fasync_helper(fd, file, on, &drv8846_from_file(file)->async);
}

static int drv8846_release(struct inode *inode, struct file *file)
{
	return drv8846_fasync(-1, file, 0);
}

static __poll_t drv8846_poll(struct file *file, poll_table *wait)
{
	struct drv8846 *motor = drv8846_from_file(file);

	poll_wait(file, &motor->wait, wait);
	guard(spinlock_irqsave)(&motor->state_lock);
	if (!motor->done)
		return 0;
	motor->done = false;
	return EPOLLIN | EPOLLRDNORM;
}

static long drv8846_ioctl(struct file *file, unsigned int cmd, unsigned long arg)
{
	struct drv8846 *motor = drv8846_from_file(file);
	void __user *user = (void __user *)arg;
	struct drv8846_run run;
	enum drv8846_state state;
	long left = 0;
	u8 up;

	switch (cmd) {
	case MOTOR_IOC_SET_AUTORUN:
		if (get_user(up, (u8 __user *)user))
			return -EFAULT;
		drv8846_start(motor, DRV8846_SPEEDUP, up == 1, motor->ramp_up_ns,
			      motor->ramp_up_ms);
		return 0;
	case MOTOR_IOC_SET_MANUALRUN:
		if (copy_from_user(&run, user, sizeof(run)))
			return -EFAULT;
		if (!run.period_ns)
			return -EINVAL;
		drv8846_start(motor, DRV8846_UNIFORMSPEED, run.up == 1,
			      run.period_ns, run.duration_ms);
		return 0;
	case MOTOR_IOC_GET_REMAIN_TIME:
		if (hrtimer_active(&motor->timer))
			left = ktime_to_ms(hrtimer_get_remaining(&motor->timer));
		return put_user(left, (long __user *)user);
	case MOTOR_IOC_GET_STATE:
		state = READ_ONCE(motor->state);
		return copy_to_user(user, &state, sizeof(state)) ? -EFAULT : 0;
	default:
		return -ENOTTY;
	}
}

static const struct file_operations drv8846_fops = {
	.owner = THIS_MODULE,
	.open = drv8846_open,
	.release = drv8846_release,
	.poll = drv8846_poll,
	.fasync = drv8846_fasync,
	.unlocked_ioctl = drv8846_ioctl,
	.compat_ioctl = compat_ptr_ioctl,
};

static int drv8846_read_profile(struct drv8846 *motor)
{
	const struct {
		const char *name;
		u32 *value;
	} props[] = {
		{ "xiaomi,ramp-up-period-ns", &motor->ramp_up_ns },
		{ "xiaomi,ramp-up-ms", &motor->ramp_up_ms },
		{ "xiaomi,high-period-ns", &motor->high_ns },
		{ "xiaomi,high-ms", &motor->high_ms },
		{ "xiaomi,ramp-down-period-ns", &motor->ramp_down_ns },
		{ "xiaomi,ramp-down-ms", &motor->ramp_down_ms },
	};
	int i, ret;

	for (i = 0; i < ARRAY_SIZE(props); i++) {
		ret = device_property_read_u32(motor->dev, props[i].name, props[i].value);
		if (ret || !*props[i].value)
			return dev_err_probe(motor->dev, ret ?: -EINVAL,
					     "invalid %s\n", props[i].name);
	}
	return 0;
}

static int drv8846_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct drv8846 *motor;
	u32 step_mode;
	int ret;

	motor = devm_kzalloc(dev, sizeof(*motor), GFP_KERNEL);
	if (!motor)
		return -ENOMEM;

	motor->dev = dev;
	platform_set_drvdata(pdev, motor);
	mutex_init(&motor->lock);
	spin_lock_init(&motor->state_lock);
	init_waitqueue_head(&motor->wait);
	INIT_WORK(&motor->work, drv8846_apply);
	hrtimer_setup(&motor->timer, drv8846_next, CLOCK_MONOTONIC, HRTIMER_MODE_REL);

	ret = drv8846_read_profile(motor);
	if (ret)
		return ret;
	ret = device_property_read_u32(dev, "xiaomi,step-mode", &step_mode);
	if (ret || step_mode > 3)
		return dev_err_probe(dev, ret ?: -EINVAL, "invalid step mode\n");

	motor->pwm = devm_pwm_get(dev, NULL);
	if (IS_ERR(motor->pwm))
		return dev_err_probe(dev, PTR_ERR(motor->pwm), "missing step PWM\n");
	motor->sleep = devm_gpiod_get(dev, "sleep", GPIOD_OUT_HIGH);
	if (IS_ERR(motor->sleep))
		return dev_err_probe(dev, PTR_ERR(motor->sleep), "missing sleep GPIO\n");
	motor->dir = devm_gpiod_get(dev, "dir", GPIOD_OUT_LOW);
	if (IS_ERR(motor->dir))
		return dev_err_probe(dev, PTR_ERR(motor->dir), "missing direction GPIO\n");
	motor->mode = devm_gpiod_get_array(dev, "mode", GPIOD_OUT_LOW);
	if (IS_ERR(motor->mode))
		return dev_err_probe(dev, PTR_ERR(motor->mode), "missing mode GPIOs\n");
	if (motor->mode->ndescs != 2)
		return dev_err_probe(dev, -EINVAL, "need two mode GPIOs\n");
	gpiod_set_value_cansleep(motor->mode->desc[0], step_mode & BIT(0));
	gpiod_set_value_cansleep(motor->mode->desc[1], !!(step_mode & BIT(1)));
	motor->power = devm_gpiod_get(dev, "power", GPIOD_OUT_HIGH);
	if (IS_ERR(motor->power))
		return dev_err_probe(dev, PTR_ERR(motor->power), "missing power GPIO\n");

	motor->miscdev.minor = MISC_DYNAMIC_MINOR;
	motor->miscdev.name = "drv8846_dev";
	motor->miscdev.fops = &drv8846_fops;
	motor->miscdev.parent = dev;
	return misc_register(&motor->miscdev);
}

static void drv8846_shutdown(struct platform_device *pdev)
{
	drv8846_stop(platform_get_drvdata(pdev));
}

static int drv8846_suspend(struct device *dev)
{
	struct drv8846 *motor = dev_get_drvdata(dev);

	drv8846_stop(motor);
	gpiod_set_value_cansleep(motor->power, 0);
	return 0;
}

static int drv8846_resume(struct device *dev)
{
	struct drv8846 *motor = dev_get_drvdata(dev);

	gpiod_set_value_cansleep(motor->power, 1);
	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(drv8846_pm_ops, drv8846_suspend, drv8846_resume);

static const struct of_device_id drv8846_of_match[] = {
	{ .compatible = "xiaomi,raphael-popup-motor" },
	{ }
};

static struct platform_driver drv8846_driver = {
	.probe = drv8846_probe,
	.shutdown = drv8846_shutdown,
	.driver = {
		.name = "drv8846",
		.of_match_table = drv8846_of_match,
		.pm = pm_sleep_ptr(&drv8846_pm_ops),
		.suppress_bind_attrs = true,
	},
};
builtin_platform_driver(drv8846_driver);

MODULE_DESCRIPTION("Xiaomi popup camera stepper motor");
MODULE_LICENSE("GPL");
