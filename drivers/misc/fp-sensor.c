// SPDX-License-Identifier: GPL-2.0-only
/*
 * Generic fingerprint sensor power and reset driver.
 *
 * The device tree node carries only the AP-side resources of the sensor:
 * its supply regulator and its reset GPIO.  The sensor's bus controller is
 * owned by the secure world applet, so the node has no bus child here.
 *
 * Userspace drives the rail and reset through /dev/fp-sensor.  Each write
 * takes one of the following commands, optionally followed by a newline:
 *
 *   power_on     enable vdd at 3.008 V, wait 30 ms, pulse reset low 5 ms,
 *                release it and wait 10 ms
 *   reset        pulse reset low 5 ms, release it and wait 10 ms
 *   power_reset  assert reset, disable vdd, wait 30 + 50 ms, enable vdd at
 *                3.008 V, wait 30 + 10 ms, release reset and wait 3 ms
 *   power_off    assert reset, disable vdd and wait 30 ms
 */

#include <linux/delay.h>
#include <linux/fs.h>
#include <linux/fp_sensor.h>
#include <linux/gpio/consumer.h>
#include <linux/miscdevice.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/platform_device.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/string.h>

#define FP_SENSOR_VDD_UV		3008000
#define FP_SENSOR_RAIL_SETTLE_MS	30
#define FP_SENSOR_RAIL_OFF_MS		50
#define FP_SENSOR_POST_ON_MS		10
#define FP_SENSOR_RESET_LOW_US		5000
#define FP_SENSOR_RESET_SETTLE_US	10000
#define FP_SENSOR_RESET_RELEASE_MS	3

struct fp_sensor {
	struct device *dev;
	struct regulator *vdd;
	struct gpio_desc *reset;
};

static DEFINE_MUTEX(fp_sensor_lock);
static struct fp_sensor *fp_sensor;

static int fp_sensor_rail_on(struct fp_sensor *sensor)
{
	int ret;

	ret = regulator_set_voltage(sensor->vdd, FP_SENSOR_VDD_UV,
				    FP_SENSOR_VDD_UV);
	if (ret)
		return ret;

	return regulator_enable(sensor->vdd);
}

static int fp_sensor_do_power_on(struct fp_sensor *sensor)
{
	int ret;

	ret = fp_sensor_rail_on(sensor);
	if (ret)
		return ret;
	msleep(FP_SENSOR_RAIL_SETTLE_MS);

	/* Active low: logical 1 holds the line physically low. */
	gpiod_set_value_cansleep(sensor->reset, 1);
	usleep_range(FP_SENSOR_RESET_LOW_US, FP_SENSOR_RESET_LOW_US + 100);
	gpiod_set_value_cansleep(sensor->reset, 0);
	usleep_range(FP_SENSOR_RESET_SETTLE_US,
		     FP_SENSOR_RESET_SETTLE_US + 1000);

	dev_info(sensor->dev, "power_on: vdd %d uV enabled, reset released\n",
		 FP_SENSOR_VDD_UV);
	return 0;
}

static int fp_sensor_do_reset(struct fp_sensor *sensor)
{
	gpiod_set_value_cansleep(sensor->reset, 1);
	usleep_range(FP_SENSOR_RESET_LOW_US, FP_SENSOR_RESET_LOW_US + 100);
	gpiod_set_value_cansleep(sensor->reset, 0);
	usleep_range(FP_SENSOR_RESET_SETTLE_US,
		     FP_SENSOR_RESET_SETTLE_US + 1000);

	dev_info(sensor->dev, "reset pulsed\n");
	return 0;
}

static int fp_sensor_do_power_reset(struct fp_sensor *sensor)
{
	int ret;

	gpiod_set_value_cansleep(sensor->reset, 1);
	ret = regulator_disable(sensor->vdd);
	if (ret)
		return ret;
	msleep(FP_SENSOR_RAIL_SETTLE_MS);
	msleep(FP_SENSOR_RAIL_OFF_MS);

	ret = fp_sensor_rail_on(sensor);
	if (ret)
		return ret;
	msleep(FP_SENSOR_RAIL_SETTLE_MS);
	msleep(FP_SENSOR_POST_ON_MS);

	gpiod_set_value_cansleep(sensor->reset, 0);
	msleep(FP_SENSOR_RESET_RELEASE_MS);

	dev_info(sensor->dev, "power_reset: rail cycled, reset released\n");
	return 0;
}

static int fp_sensor_do_power_off(struct fp_sensor *sensor)
{
	int ret;

	gpiod_set_value_cansleep(sensor->reset, 1);
	if (!regulator_is_enabled(sensor->vdd))
		return 0;

	ret = regulator_disable(sensor->vdd);
	if (ret)
		return ret;
	msleep(FP_SENSOR_RAIL_SETTLE_MS);

	dev_info(sensor->dev, "power_off: reset asserted, vdd disabled\n");
	return 0;
}

static ssize_t fp_sensor_write(struct file *file, const char __user *buf,
			       size_t count, loff_t *ppos)
{
	char cmd[16];
	size_t len;
	int ret;

	if (!count || count >= sizeof(cmd))
		return -EINVAL;
	if (copy_from_user(cmd, buf, count))
		return -EFAULT;
	cmd[count] = '\0';
	len = strcspn(cmd, " \t\r\n");
	cmd[len] = '\0';

	mutex_lock(&fp_sensor_lock);
	if (!fp_sensor) {
		ret = -ENODEV;
		goto out;
	}

	if (!strcmp(cmd, "power_on"))
		ret = fp_sensor_do_power_on(fp_sensor);
	else if (!strcmp(cmd, "reset"))
		ret = fp_sensor_do_reset(fp_sensor);
	else if (!strcmp(cmd, "power_reset"))
		ret = fp_sensor_do_power_reset(fp_sensor);
	else if (!strcmp(cmd, "power_off"))
		ret = fp_sensor_do_power_off(fp_sensor);
	else
		ret = -EINVAL;

out:
	mutex_unlock(&fp_sensor_lock);
	return ret < 0 ? ret : count;
}

static const struct file_operations fp_sensor_fops = {
	.owner = THIS_MODULE,
	.write = fp_sensor_write,
};

static struct miscdevice fp_sensor_misc = {
	.minor = MISC_DYNAMIC_MINOR,
	.name = "fp-sensor",
	.fops = &fp_sensor_fops,
	.mode = 0600,
};

int fp_sensor_power_on(void)
{
	int ret;

	mutex_lock(&fp_sensor_lock);
	ret = fp_sensor ? fp_sensor_do_power_on(fp_sensor) : -ENODEV;
	mutex_unlock(&fp_sensor_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(fp_sensor_power_on);

int fp_sensor_reset(void)
{
	int ret;

	mutex_lock(&fp_sensor_lock);
	ret = fp_sensor ? fp_sensor_do_reset(fp_sensor) : -ENODEV;
	mutex_unlock(&fp_sensor_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(fp_sensor_reset);

int fp_sensor_power_reset(void)
{
	int ret;

	mutex_lock(&fp_sensor_lock);
	ret = fp_sensor ? fp_sensor_do_power_reset(fp_sensor) : -ENODEV;
	mutex_unlock(&fp_sensor_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(fp_sensor_power_reset);

int fp_sensor_power_off(void)
{
	int ret;

	mutex_lock(&fp_sensor_lock);
	ret = fp_sensor ? fp_sensor_do_power_off(fp_sensor) : -ENODEV;
	mutex_unlock(&fp_sensor_lock);
	return ret;
}
EXPORT_SYMBOL_GPL(fp_sensor_power_off);

static int fp_sensor_probe(struct platform_device *pdev)
{
	struct device *dev = &pdev->dev;
	struct fp_sensor *sensor;
	int ret;

	sensor = devm_kzalloc(dev, sizeof(*sensor), GFP_KERNEL);
	if (!sensor)
		return -ENOMEM;

	sensor->dev = dev;
	sensor->vdd = devm_regulator_get(dev, "vdd");
	if (IS_ERR(sensor->vdd))
		return PTR_ERR(sensor->vdd);

	/*
	 * Active low reset: start with the line physically low so the sensor
	 * stays in reset until userspace powers it.
	 */
	sensor->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(sensor->reset))
		return PTR_ERR(sensor->reset);

	platform_set_drvdata(pdev, sensor);

	mutex_lock(&fp_sensor_lock);
	if (fp_sensor) {
		mutex_unlock(&fp_sensor_lock);
		return -EBUSY;
	}
	fp_sensor = sensor;
	mutex_unlock(&fp_sensor_lock);

	ret = misc_register(&fp_sensor_misc);
	if (ret) {
		mutex_lock(&fp_sensor_lock);
		fp_sensor = NULL;
		mutex_unlock(&fp_sensor_lock);
		return ret;
	}

	dev_info(dev, "fingerprint sensor power/reset on /dev/fp-sensor\n");
	return 0;
}

static void fp_sensor_remove(struct platform_device *pdev)
{
	struct fp_sensor *sensor = platform_get_drvdata(pdev);

	misc_deregister(&fp_sensor_misc);
	mutex_lock(&fp_sensor_lock);
	if (fp_sensor == sensor)
		fp_sensor = NULL;
	mutex_unlock(&fp_sensor_lock);
}

static const struct of_device_id fp_sensor_of_match[] = {
	{ .compatible = "oplus,fp_spi" },
	{ }
};
MODULE_DEVICE_TABLE(of, fp_sensor_of_match);

static struct platform_driver fp_sensor_driver = {
	.probe = fp_sensor_probe,
	.remove = fp_sensor_remove,
	.driver = {
		.name = "fp-sensor",
		.of_match_table = fp_sensor_of_match,
	},
};
module_platform_driver(fp_sensor_driver);

MODULE_DESCRIPTION("Generic fingerprint sensor power and reset driver");
MODULE_LICENSE("GPL");
