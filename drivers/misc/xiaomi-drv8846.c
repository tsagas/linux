// SPDX-License-Identifier: GPL-2.0
/*
 * TI DRV8846 PWM-driven pop-up camera stepper driver for Xiaomi Mi 9T Pro (raphael)
 *
 * Verified against cnb raphael-sm8150.dtsi:
 *  - STEP PWM: PM8150L GPIO10 (&pm8150l_lpg channel 3 / 0xbc00)
 *  - Microstep mode 2 (1/4 step): M0 = 0, M1 = 1
 *  - Power rail enable: TLMM GPIO 130 (motor,gpio-pwren)
 *  - Trapezoidal profile: 50ms @ 625000ns -> 720ms @ 52083ns -> 50ms @ 625000ns
 */

#include <linux/delay.h>
#include <linux/device.h>
#include <linux/fs.h>
#include <linux/gpio/consumer.h>
#include <linux/ioctl.h>
#include <linux/kernel.h>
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

#define DRV8846_RAMPUP_PERIOD_NS	625000U
#define DRV8846_RAMPUP_MS		50U
#define DRV8846_HIGH_PERIOD_NS		52083U
#define DRV8846_HIGH_UP_MS		720U
#define DRV8846_HIGH_DOWN_MS		720U
#define DRV8846_RAMPDOWN_PERIOD_NS	625000U
#define DRV8846_RAMPDOWN_MS		50U

#define DRV8846_MIN_PERIOD_NS		20000U
#define DRV8846_MAX_PERIOD_NS		2000000U
#define DRV8846_MIN_HIGH_MS		50U
#define DRV8846_MAX_HIGH_MS		1000U
#define DRV8846_WAKE_US			2000U

#define MOTOR_IOC_MAGIC			'M'
#define MOTOR_IOC_UP			_IO(MOTOR_IOC_MAGIC, 1)
#define MOTOR_IOC_DOWN			_IO(MOTOR_IOC_MAGIC, 2)
#define MOTOR_IOC_STOP			_IO(MOTOR_IOC_MAGIC, 3)

struct xiaomi_drv8846 {
	struct device *dev;
	struct miscdevice miscdev;
	struct pwm_device *pwm;
	struct regulator *vm_supply;

	struct gpio_desc *pwren_gpio;
	struct gpio_desc *sleep_gpio;
	struct gpio_desc *dir_gpio;
	struct gpio_desc *mode0_gpio;
	struct gpio_desc *mode1_gpio;

	struct work_struct move_work;
	struct mutex lock;

	u32 rampup_period_ns;
	u32 rampup_ms;
	u32 high_period_ns;
	u32 up_high_ms;
	u32 down_high_ms;
	u32 rampdown_period_ns;
	u32 rampdown_ms;
	u32 step_mode;

	bool req_extend;
	bool running;
	bool abort_req;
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
	if (m->pwren_gpio)
		gpiod_set_value_cansleep(m->pwren_gpio, 0);

	if (m->running && m->vm_supply)
		regulator_disable(m->vm_supply);

	m->running = false;
}

static int drv8846_apply_pwm(struct xiaomi_drv8846 *m, u32 period_ns)
{
	struct pwm_state state;

	pwm_init_state(m->pwm, &state);
	state.period = period_ns;
	state.duty_cycle = period_ns / 2;
	state.enabled = true;
	return pwm_apply_might_sleep(m->pwm, &state);
}

static bool drv8846_wait_abortable(struct xiaomi_drv8846 *m, u32 duration_ms)
{
	u32 elapsed = 0;

	while (elapsed < duration_ms) {
		u32 slice = min(10U, duration_ms - elapsed);

		if (READ_ONCE(m->abort_req))
			return false;
		usleep_range(slice * 1000, slice * 1000 + 300);
		elapsed += slice;
	}
	return !READ_ONCE(m->abort_req);
}

static void drv8846_set_step_mode(struct xiaomi_drv8846 *m)
{
	/*
	 * TI DRV8846 truth table (low/high GPIO drive):
	 *   mode 0 (full step): M0 = 0, M1 = 0
	 *   mode 1 (1/2 step):  M0 = 1, M1 = 0
	 *   mode 2 (1/4 step):  M0 = 0, M1 = 1  <-- raphael factory motor,step-mode = <2>
	 *   mode 3 (1/16 step): M0 = 1, M1 = 1
	 */
	int m0 = (m->step_mode == 1 || m->step_mode >= 3) ? 1 : 0;
	int m1 = (m->step_mode >= 2) ? 1 : 0;

	if (m->mode0_gpio)
		gpiod_set_value_cansleep(m->mode0_gpio, m0);
	if (m->mode1_gpio)
		gpiod_set_value_cansleep(m->mode1_gpio, m1);
}

static void drv8846_move_work_fn(struct work_struct *work)
{
	struct xiaomi_drv8846 *m =
		container_of(work, struct xiaomi_drv8846, move_work);
	u32 high_ms;

	mutex_lock(&m->lock);
	high_ms = m->req_extend ? m->up_high_ms : m->down_high_ms;

	if (m->rampup_ms && !READ_ONCE(m->abort_req)) {
		if (drv8846_apply_pwm(m, m->rampup_period_ns))
			goto out_off;
		mutex_unlock(&m->lock);
		if (!drv8846_wait_abortable(m, m->rampup_ms)) {
			mutex_lock(&m->lock);
			goto out_off;
		}
		mutex_lock(&m->lock);
	}

	if (!READ_ONCE(m->abort_req)) {
		if (drv8846_apply_pwm(m, m->high_period_ns))
			goto out_off;
		mutex_unlock(&m->lock);
		if (!drv8846_wait_abortable(m, high_ms)) {
			mutex_lock(&m->lock);
			goto out_off;
		}
		mutex_lock(&m->lock);
	}

	if (m->rampdown_ms && !READ_ONCE(m->abort_req)) {
		if (drv8846_apply_pwm(m, m->rampdown_period_ns))
			goto out_off;
		mutex_unlock(&m->lock);
		drv8846_wait_abortable(m, m->rampdown_ms);
		mutex_lock(&m->lock);
	}

out_off:
	drv8846_coils_off_locked(m);
	mutex_unlock(&m->lock);
}

static void drv8846_halt_sync(struct xiaomi_drv8846 *m)
{
	WRITE_ONCE(m->abort_req, true);
	cancel_work_sync(&m->move_work);
	mutex_lock(&m->lock);
	drv8846_coils_off_locked(m);
	WRITE_ONCE(m->abort_req, false);
	mutex_unlock(&m->lock);
}

static int drv8846_start_move(struct xiaomi_drv8846 *m, bool extend)
{
	int ret;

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

	if (m->pwren_gpio) {
		gpiod_set_value_cansleep(m->pwren_gpio, 1);
		usleep_range(1000, 1500);
	}

	drv8846_set_step_mode(m);
	gpiod_set_value_cansleep(m->dir_gpio, extend ^ m->invert_dir);
	gpiod_set_value_cansleep(m->sleep_gpio, 1);
	usleep_range(DRV8846_WAKE_US, DRV8846_WAKE_US + 500);

	WRITE_ONCE(m->abort_req, false);
	m->req_extend = extend;
	m->running = true;
	schedule_work(&m->move_work);
	mutex_unlock(&m->lock);
	return 0;
}

static int drv8846_exec_cmd(struct xiaomi_drv8846 *m, const char *cmd)
{
	if (sysfs_streq(cmd, "up"))
		return drv8846_start_move(m, true);
	if (sysfs_streq(cmd, "down"))
		return drv8846_start_move(m, false);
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

static ssize_t up_duration_ms_show(struct device *dev,
				   struct device_attribute *attr, char *buf)
{
	struct xiaomi_drv8846 *m = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", m->up_high_ms);
}

static ssize_t up_duration_ms_store(struct device *dev,
				    struct device_attribute *attr,
				    const char *buf, size_t count)
{
	struct xiaomi_drv8846 *m = dev_get_drvdata(dev);
	u32 val;
	int ret = kstrtou32(buf, 10, &val);

	if (ret)
		return ret;
	if (val < DRV8846_MIN_HIGH_MS || val > DRV8846_MAX_HIGH_MS)
		return -EINVAL;

	mutex_lock(&m->lock);
	m->up_high_ms = val;
	mutex_unlock(&m->lock);
	return count;
}
static DEVICE_ATTR_RW(up_duration_ms);

static ssize_t down_duration_ms_show(struct device *dev,
				     struct device_attribute *attr, char *buf)
{
	struct xiaomi_drv8846 *m = dev_get_drvdata(dev);

	return sysfs_emit(buf, "%u\n", m->down_high_ms);
}

static ssize_t down_duration_ms_store(struct device *dev,
				      struct device_attribute *attr,
				      const char *buf, size_t count)
{
	struct xiaomi_drv8846 *m = dev_get_drvdata(dev);
	u32 val;
	int ret = kstrtou32(buf, 10, &val);

	if (ret)
		return ret;
	if (val < DRV8846_MIN_HIGH_MS || val > DRV8846_MAX_HIGH_MS)
		return -EINVAL;

	mutex_lock(&m->lock);
	m->down_high_ms = val;
	mutex_unlock(&m->lock);
	return count;
}
static DEVICE_ATTR_RW(down_duration_ms);

static struct attribute *drv8846_attrs[] = {
	&dev_attr_action.attr,
	&dev_attr_up_duration_ms.attr,
	&dev_attr_down_duration_ms.attr,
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
		return drv8846_start_move(m, true);
	case MOTOR_IOC_DOWN:
		return drv8846_start_move(m, false);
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
	INIT_WORK(&m->move_work, drv8846_move_work_fn);

	m->pwm = devm_pwm_get(dev, NULL);
	if (IS_ERR(m->pwm))
		return dev_err_probe(dev, PTR_ERR(m->pwm),
				     "Failed to get STEP PWM\n");

	m->pwren_gpio = devm_gpiod_get_optional(dev, "pwren", GPIOD_OUT_LOW);
	if (IS_ERR(m->pwren_gpio))
		return dev_err_probe(dev, PTR_ERR(m->pwren_gpio),
				     "Failed to get pwren GPIO\n");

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

	m->vm_supply = devm_regulator_get_optional(dev, "vm");
	if (IS_ERR(m->vm_supply)) {
		if (PTR_ERR(m->vm_supply) != -ENODEV)
			return PTR_ERR(m->vm_supply);
		m->vm_supply = NULL;
	}

	m->rampup_period_ns = DRV8846_RAMPUP_PERIOD_NS;
	m->rampup_ms = DRV8846_RAMPUP_MS;
	m->high_period_ns = DRV8846_HIGH_PERIOD_NS;
	m->up_high_ms = DRV8846_HIGH_UP_MS;
	m->down_high_ms = DRV8846_HIGH_DOWN_MS;
	m->rampdown_period_ns = DRV8846_RAMPDOWN_PERIOD_NS;
	m->rampdown_ms = DRV8846_RAMPDOWN_MS;
	m->step_mode = 2;

	device_property_read_u32(dev, "xiaomi,rampup-period-ns", &m->rampup_period_ns);
	device_property_read_u32(dev, "xiaomi,rampup-duration-ms", &m->rampup_ms);
	device_property_read_u32(dev, "xiaomi,high-period-ns", &m->high_period_ns);
	device_property_read_u32(dev, "xiaomi,up-duration-ms", &m->up_high_ms);
	device_property_read_u32(dev, "xiaomi,down-duration-ms", &m->down_high_ms);
	device_property_read_u32(dev, "xiaomi,rampdown-period-ns", &m->rampdown_period_ns);
	device_property_read_u32(dev, "xiaomi,rampdown-duration-ms", &m->rampdown_ms);
	device_property_read_u32(dev, "xiaomi,step-mode", &m->step_mode);
	m->invert_dir = device_property_read_bool(dev, "xiaomi,invert-direction");

	m->high_period_ns = clamp(m->high_period_ns, DRV8846_MIN_PERIOD_NS,
				  DRV8846_MAX_PERIOD_NS);
	m->up_high_ms = clamp(m->up_high_ms, DRV8846_MIN_HIGH_MS,
			      DRV8846_MAX_HIGH_MS);
	m->down_high_ms = clamp(m->down_high_ms, DRV8846_MIN_HIGH_MS,
				DRV8846_MAX_HIGH_MS);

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
