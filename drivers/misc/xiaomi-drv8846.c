// SPDX-License-Identifier: GPL-2.0
/*
 * TI DRV8846 PWM-driven pop-up camera stepper driver for Xiaomi Mi 9T Pro (raphael)
 *
 * Verified raphael waveform parameters:
 *  - STEP PWM routed via PM8150L GPIO10 (LPG/PWM 0xbc00), period = 62500 ns (16 kHz)
 *  - Extend window:  dir = 1, duration = 770 ms
 *  - Retract window: dir = 0, duration = 990 ms
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/ioctl.h>
#include <linux/jiffies.h>
#include <linux/kernel.h>
#include <linux/math64.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/pwm.h>
#include <linux/regulator/consumer.h>
#include <linux/sysfs.h>
#include <linux/uaccess.h>
#include <linux/workqueue.h>

#define DRV8846_DEFAULT_PERIOD_NS	62500U
#define DRV8846_MIN_PERIOD_NS		20000U
#define DRV8846_MAX_PERIOD_NS		2000000U

#define DRV8846_DEFAULT_UP_MS		770U
#define DRV8846_DEFAULT_DOWN_MS		990U
#define DRV8846_MIN_DURATION_MS		50U
#define DRV8846_MAX_DURATION_MS		1050U
#define DRV8846_WAKE_US			1500U

#define MOTOR_IOC_MAGIC			'M'
#define MOTOR_IOC_UP			_IO(MOTOR_IOC_MAGIC, 1)
#define MOTOR_IOC_DOWN			_IO(MOTOR_IOC_MAGIC, 2)
#define MOTOR_IOC_STOP			_IO(MOTOR_IOC_MAGIC, 3)

struct xiaomi_drv8846 {
	struct device *dev;
	struct miscdevice miscdev;
	struct pwm_device *pwm;
	struct regulator *vm_supply;

	struct gpio_desc *sleep_gpio;
	struct gpio_desc *dir_gpio;
	struct gpio_desc *mode0_gpio;
	struct gpio_desc *mode1_gpio;
	struct gpio_desc *fault_gpio;

	struct delayed_work stop_work;
	struct mutex lock;

	u32 period_ns;
	u32 up_duration_ms;
	u32 down_duration_ms;
	bool running;
	bool invert_dir;
};

static void drv8846_coils_off_locked(struct xiaomi_drv8846 *m)
{
	struct pwm_state state;

	pwm_get_state(m->pwm, &state);
	if (state.enabled) {
		state.enabled = false;
		pwm_apply_might_sleep(m->pwm, &state);
	}

	gpiod_set_value_cansleep(m->sleep_gpio, 0);

	if (m->running && m->vm_supply)
		regulator_disable(m->vm_supply);

	m->running = false;
}

static void drv8846_stop_work_fn(struct work_struct *work)
{
	struct xiaomi_drv8846 *m =
		container_of(to_delayed_work(work), struct xiaomi_drv8846, stop_work);

	mutex_lock(&m->lock);
	drv8846_coils_off_locked(m);
	mutex_unlock(&m->lock);
}

static void drv8846_halt_sync(struct xiaomi_drv8846 *m)
{
	cancel_delayed_work_sync(&m->stop_work);
	mutex_lock(&m->lock);
	drv8846_coils_off_locked(m);
	mutex_unlock(&m->lock);
}

static int drv8846_move(struct xiaomi_drv8846 *m, bool extend, u32 duration_ms)
{
	struct pwm_state state;
	int ret;

	if (duration_ms < DRV8846_MIN_DURATION_MS ||
	    duration_ms > DRV8846_MAX_DURATION_MS)
		return -EINVAL;

	mutex_lock(&m->lock);
	if (m->running) {
		mutex_unlock(&m->lock);
		return -EBUSY;
	}

	if (m->vm_supply) {
		ret = regulator_enable(m->vm_supply);
		if (ret) {
			mutex_unlock(&m->lock);
			return ret;
		}
	}

	if (m->mode0_gpio)
		gpiod_set_value_cansleep(m->mode0_gpio, 1);
	if (m->mode1_gpio)
		gpiod_set_value_cansleep(m->mode1_gpio, 1);

	gpiod_set_value_cansleep(m->dir_gpio, extend ^ m->invert_dir);
	gpiod_set_value_cansleep(m->sleep_gpio, 1);
	usleep_range(DRV8846_WAKE_US, DRV8846_WAKE_US + 500);

	pwm_init_state(m->pwm, &state);
	state.period = m->period_ns;
	state.duty_cycle = m->period_ns / 2;
	state.enabled = true;

	ret = pwm_apply_might_sleep(m->pwm, &state);
	if (ret) {
		gpiod_set_value_cansleep(m->sleep_gpio, 0);
		if (m->vm_supply)
			regulator_disable(m->vm_supply);
		mutex_unlock(&m->lock);
		return ret;
	}

	m->running = true;
	schedule_delayed_work(&m->stop_work, msecs_to_jiffies(duration_ms));
	mutex_unlock(&m->lock);
	return 0;
}

static int drv8846_exec_cmd(struct xiaomi_drv8846 *m, const char *cmd)
{
	if (sysfs_streq(cmd, "up"))
		return drv8846_move(m, true, m->up_duration_ms);
	if (sysfs_streq(cmd, "down"))
		return drv8846_move(m, false, m->down_duration_ms);
	if (sysfs_streq(cmd, "stop")) {
		drv8846_halt_sync(m);
		return 0;
	}
	return -EINVAL;
}

static ssize_t action_store(struct device *dev, struct device_attribute *attr,
			    const char *buf, size_t count)
{
	struct xiaomi_drv8846 *m = dev_get_drvdata(dev);
	int ret = drv8846_exec_cmd(m, buf);

	return ret ? ret : count;
}
static DEVICE_ATTR_WO(action);

static ssize_t period_ns_show(struct device *dev, struct device_attribute *attr,
			      char *buf)
{
	struct xiaomi_drv8846 *m = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", m->period_ns);
}

static ssize_t period_ns_store(struct device *dev, struct device_attribute *attr,
			       const char *buf, size_t count)
{
	struct xiaomi_drv8846 *m = dev_get_drvdata(dev);
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	if (val < DRV8846_MIN_PERIOD_NS || val > DRV8846_MAX_PERIOD_NS)
		return -EINVAL;

	mutex_lock(&m->lock);
	m->period_ns = val;
	mutex_unlock(&m->lock);
	return count;
}
static DEVICE_ATTR_RW(period_ns);

static ssize_t up_duration_ms_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct xiaomi_drv8846 *m = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", m->up_duration_ms);
}

static ssize_t up_duration_ms_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct xiaomi_drv8846 *m = dev_get_drvdata(dev);
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	if (val < DRV8846_MIN_DURATION_MS || val > DRV8846_MAX_DURATION_MS)
		return -EINVAL;

	mutex_lock(&m->lock);
	m->up_duration_ms = val;
	mutex_unlock(&m->lock);
	return count;
}
static DEVICE_ATTR_RW(up_duration_ms);

static ssize_t down_duration_ms_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct xiaomi_drv8846 *m = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", m->down_duration_ms);
}

static ssize_t down_duration_ms_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct xiaomi_drv8846 *m = dev_get_drvdata(dev);
	u32 val;
	int ret;

	ret = kstrtou32(buf, 10, &val);
	if (ret)
		return ret;
	if (val < DRV8846_MIN_DURATION_MS || val > DRV8846_MAX_DURATION_MS)
		return -EINVAL;

	mutex_lock(&m->lock);
	m->down_duration_ms = val;
	mutex_unlock(&m->lock);
	return count;
}
static DEVICE_ATTR_RW(down_duration_ms);

static ssize_t fault_show(struct device *dev, struct device_attribute *attr,
			  char *buf)
{
	struct xiaomi_drv8846 *m = dev_get_drvdata(dev);
	int val = m->fault_gpio ? gpiod_get_value_cansleep(m->fault_gpio) : 0;

	return sysfs_emit(buf, "%d\n", val < 0 ? 0 : val);
}
static DEVICE_ATTR_RO(fault);

static struct attribute *drv8846_attrs[] = {
	&dev_attr_action.attr,
	&dev_attr_period_ns.attr,
	&dev_attr_up_duration_ms.attr,
	&dev_attr_down_duration_ms.attr,
	&dev_attr_fault.attr,
	NULL,
};
ATTRIBUTE_GROUPS(drv8846);

static ssize_t drv8846_dev_write(struct file *filp, const char __user *ubuf,
				 size_t count, loff_t *ppos)
{
	struct xiaomi_drv8846 *m =
		container_of(filp->private_data, struct xiaomi_drv8846, miscdev);
	char kbuf[16];
	size_t len = min(count, sizeof(kbuf) - 1);
	int ret;

	if (copy_from_user(kbuf, ubuf, len))
		return -EFAULT;
	kbuf[len] = '\0';

	ret = drv8846_exec_cmd(m, kbuf);
	return ret ? ret : count;
}

static long drv8846_dev_ioctl(struct file *filp, unsigned int cmd,
			      unsigned long arg)
{
	struct xiaomi_drv8846 *m =
		container_of(filp->private_data, struct xiaomi_drv8846, miscdev);

	switch (cmd) {
	case MOTOR_IOC_UP:
		return drv8846_move(m, true, m->up_duration_ms);
	case MOTOR_IOC_DOWN:
		return drv8846_move(m, false, m->down_duration_ms);
	case MOTOR_IOC_STOP:
		drv8846_halt_sync(m);
		return 0;
	default:
		return -ENOTTY;
	}
}

static const struct file_operations drv8846_fops = {
	.owner		= THIS_MODULE,
	.write		= drv8846_dev_write,
	.unlocked_ioctl	= drv8846_dev_ioctl,
	.compat_ioctl	= compat_ptr_ioctl,
};

static int drv8846_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct xiaomi_drv8846 *m;
	int ret;

	m = devm_kzalloc(dev, sizeof(*m), GFP_KERNEL);
	if (!m)
		return -ENOMEM;

	m->dev = dev;
	mutex_init(&m->lock);
	INIT_DELAYED_WORK(&m->stop_work, drv8846_stop_work_fn);

	m->pwm = devm_pwm_get(dev, NULL);
	if (IS_ERR(m->pwm))
		return dev_err_probe(dev, PTR_ERR(m->pwm),
				     "Failed to get STEP PWM\n");

	m->sleep_gpio = devm_gpiod_get(dev, "sleep", GPIOD_OUT_LOW);
	if (IS_ERR(m->sleep_gpio))
		return dev_err_probe(dev, PTR_ERR(m->sleep_gpio),
				     "Failed to get sleep GPIO\n");

	m->dir_gpio = devm_gpiod_get(dev, "dir", GPIOD_OUT_LOW);
	if (IS_ERR(m->dir_gpio))
		return dev_err_probe(dev, PTR_ERR(m->dir_gpio),
				     "Failed to get dir GPIO\n");

	m->mode0_gpio = devm_gpiod_get_optional(dev, "mode0", GPIOD_OUT_LOW);
	if (IS_ERR(m->mode0_gpio))
		return PTR_ERR(m->mode0_gpio);

	m->mode1_gpio = devm_gpiod_get_optional(dev, "mode1", GPIOD_OUT_LOW);
	if (IS_ERR(m->mode1_gpio))
		return PTR_ERR(m->mode1_gpio);

	m->fault_gpio = devm_gpiod_get_optional(dev, "fault", GPIOD_IN);
	if (IS_ERR(m->fault_gpio))
		return PTR_ERR(m->fault_gpio);

	m->vm_supply = devm_regulator_get_optional(dev, "vm");
	if (IS_ERR(m->vm_supply)) {
		if (PTR_ERR(m->vm_supply) != -ENODEV)
			return PTR_ERR(m->vm_supply);
		m->vm_supply = NULL;
	}

	m->period_ns = DRV8846_DEFAULT_PERIOD_NS;
	device_property_read_u32(dev, "xiaomi,period-ns", &m->period_ns);
	m->period_ns = clamp(m->period_ns, DRV8846_MIN_PERIOD_NS,
			     DRV8846_MAX_PERIOD_NS);

	m->up_duration_ms = DRV8846_DEFAULT_UP_MS;
	device_property_read_u32(dev, "xiaomi,up-duration-ms", &m->up_duration_ms);
	m->up_duration_ms = clamp(m->up_duration_ms, DRV8846_MIN_DURATION_MS,
				  DRV8846_MAX_DURATION_MS);

	m->down_duration_ms = DRV8846_DEFAULT_DOWN_MS;
	device_property_read_u32(dev, "xiaomi,down-duration-ms", &m->down_duration_ms);
	m->down_duration_ms = clamp(m->down_duration_ms, DRV8846_MIN_DURATION_MS,
				    DRV8846_MAX_DURATION_MS);

	m->invert_dir = device_property_read_bool(dev, "xiaomi,invert-direction");

	m->miscdev.minor = MISC_DYNAMIC_MINOR;
	m->miscdev.name = "drv8846";
	m->miscdev.fops = &drv8846_fops;
	m->miscdev.parent = dev;

	platform_set_drvdata(pdev, m);

	ret = misc_register(&m->miscdev);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to register /dev/drv8846\n");

	return 0;
}

static void drv8846_shutdown(struct platform_device *pdev)
{
	struct xiaomi_drv8846 *m = platform_get_drvdata(pdev);

	drv8846_halt_sync(m);
}

static void drv8846_remove(struct platform_device *pdev)
{
	struct xiaomi_drv8846 *m = platform_get_drvdata(pdev);

	misc_deregister(&m->miscdev);
	drv8846_halt_sync(m);
}

static const struct of_device_id drv8846_of_match[] = {
	{ .compatible = "xiaomi,raphael-drv8846" },
	{ .compatible = "ti,drv8846" },
	{ }
};
MODULE_DEVICE_TABLE(of, drv8846_of_match);

static struct platform_driver drv8846_driver = {
	.probe		= drv8846_probe,
	.remove		= drv8846_remove,
	.shutdown	= drv8846_shutdown,
	.driver		= {
		.name		= "xiaomi-drv8846",
		.of_match_table	= drv8846_of_match,
		.dev_groups	= drv8846_groups,
	},
};
module_platform_driver(drv8846_driver);

MODULE_DESCRIPTION("Xiaomi raphael TI DRV8846 PWM pop-up camera motor driver");
MODULE_LICENSE("GPL");
