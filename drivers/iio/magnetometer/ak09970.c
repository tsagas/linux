// SPDX-License-Identifier: GPL-2.0
/*
 * AKM AK09970 3D Digital Hall Sensor IIO driver for Xiaomi raphael (Linux 7.x)
 *
 * Confirmed on raphael i2c@890000 (&i2c4) at 0x0c:
 *  - Active continuous mode: reg 0x21 (CNTL2) = 0x0e
 *  - Power-down mode:        reg 0x21 (CNTL2) = 0x00
 */

#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/iio/iio.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/of.h>
#include <linux/pm.h>
#include <linux/regulator/consumer.h>

#define AK09970_REG_WIA			0x00
#define AK09970_COMPANY_ID		0x48

#define AK09970_REG_ST_XYZ		0x17
#define AK09970_REG_CNTL2		0x21
#define AK09970_MODE_POWER_DOWN		0x00
#define AK09970_MODE_CONT_ACTIVE	0x0e

struct ak09970_data {
	struct i2c_client *client;
	struct gpio_desc *reset_gpio;
	struct mutex lock;
};

static int ak09970_read_block(struct i2c_client *client, u8 reg, u8 *buf,
			      u16 len)
{
	struct i2c_msg msgs[2] = {
		{
			.addr = client->addr,
			.flags = 0,
			.len = 1,
			.buf = &reg,
		},
		{
			.addr = client->addr,
			.flags = I2C_M_RD,
			.len = len,
			.buf = buf,
		},
	};
	int ret = i2c_transfer(client->adapter, msgs, ARRAY_SIZE(msgs));

	return (ret == ARRAY_SIZE(msgs)) ? 0 : (ret < 0 ? ret : -EIO);
}

static int ak09970_write_reg(struct i2c_client *client, u8 reg, u8 val)
{
	u8 buf[2] = { reg, val };
	struct i2c_msg msg = {
		.addr = client->addr,
		.flags = 0,
		.len = sizeof(buf),
		.buf = buf,
	};
	int ret = i2c_transfer(client->adapter, &msg, 1);

	return (ret == 1) ? 0 : (ret < 0 ? ret : -EIO);
}

static int ak09970_read_axis(struct ak09970_data *data, int axis_idx, int *val)
{
	u8 buf[8];
	s16 raw;
	int ret;

	mutex_lock(&data->lock);
	ret = ak09970_read_block(data->client, AK09970_REG_ST_XYZ,
				 buf, sizeof(buf));
	mutex_unlock(&data->lock);
	if (ret)
		return ret;

	raw = (s16)((buf[2 + axis_idx * 2] << 8) | buf[3 + axis_idx * 2]);
	*val = raw;
	return IIO_VAL_INT;
}

static int ak09970_read_raw(struct iio_dev *indio_dev,
			    struct iio_chan_spec const *chan,
			    int *val, int *val2, long mask)
{
	struct ak09970_data *data = iio_priv(indio_dev);

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		return ak09970_read_axis(data, chan->address, val);
	case IIO_CHAN_INFO_SCALE:
		/* 1.1 uT/LSB -> 0.011 Gauss/LSB in IIO_MAGN */
		*val = 0;
		*val2 = 11000;
		return IIO_VAL_INT_PLUS_MICRO;
	default:
		return -EINVAL;
	}
}

#define AK09970_MAGN_CHANNEL(_axis, _idx) {				\
	.type = IIO_MAGN,						\
	.modified = 1,							\
	.channel2 = IIO_MOD_##_axis,					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),			\
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),		\
	.address = (_idx),						\
}

static const struct iio_chan_spec ak09970_channels[] = {
	AK09970_MAGN_CHANNEL(X, 0),
	AK09970_MAGN_CHANNEL(Y, 1),
	AK09970_MAGN_CHANNEL(Z, 2),
};

static const struct iio_info ak09970_info = {
	.read_raw = ak09970_read_raw,
};

static void ak09970_power_down_action(void *priv)
{
	struct i2c_client *client = priv;

	ak09970_write_reg(client, AK09970_REG_CNTL2, AK09970_MODE_POWER_DOWN);
}

static int ak09970_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ak09970_data *data;
	struct iio_dev *indio_dev;
	u8 wia[2] = { 0 };
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->client = client;
	mutex_init(&data->lock);
	i2c_set_clientdata(client, indio_dev);

	ret = devm_regulator_get_enable_optional(dev, "vdd");
	if (ret && ret != -ENODEV)
		return dev_err_probe(dev, ret, "Failed to enable vdd supply\n");

	data->reset_gpio = devm_gpiod_get_optional(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(data->reset_gpio))
		return PTR_ERR(data->reset_gpio);

	if (data->reset_gpio) {
		usleep_range(1000, 2000);
		gpiod_set_value_cansleep(data->reset_gpio, 0);
		usleep_range(5000, 6000);
	}

	ret = ak09970_read_block(client, AK09970_REG_WIA, wia, sizeof(wia));
	if (ret)
		return dev_err_probe(dev, ret, "Failed to read AK09970 WIA\n");

	if (wia[0] != AK09970_COMPANY_ID)
		dev_warn(dev, "Unexpected AKM company ID: 0x%02x (dev 0x%02x)\n",
			 wia[0], wia[1]);

	ret = ak09970_write_reg(client, AK09970_REG_CNTL2,
				AK09970_MODE_CONT_ACTIVE);
	if (ret)
		return dev_err_probe(dev, ret, "Failed to start continuous mode\n");

	ret = devm_add_action_or_reset(dev, ak09970_power_down_action, client);
	if (ret)
		return ret;

	indio_dev->name = "ak09970";
	indio_dev->info = &ak09970_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = ak09970_channels;
	indio_dev->num_channels = ARRAY_SIZE(ak09970_channels);

	return devm_iio_device_register(dev, indio_dev);
}

static int ak09970_suspend(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);

	return ak09970_write_reg(client, AK09970_REG_CNTL2,
				 AK09970_MODE_POWER_DOWN);
}

static int ak09970_resume(struct device *dev)
{
	struct i2c_client *client = to_i2c_client(dev);

	return ak09970_write_reg(client, AK09970_REG_CNTL2,
				 AK09970_MODE_CONT_ACTIVE);
}

static DEFINE_SIMPLE_DEV_PM_OPS(ak09970_pm_ops, ak09970_suspend, ak09970_resume);

static const struct of_device_id ak09970_of_match[] = {
	{ .compatible = "akm,ak09970" },
	{ .compatible = "akm,akm09970" },
	{ }
};
MODULE_DEVICE_TABLE(of, ak09970_of_match);

static struct i2c_driver ak09970_driver = {
	.driver = {
		.name = "ak09970",
		.of_match_table = ak09970_of_match,
		.pm = pm_sleep_ptr(&ak09970_pm_ops),
	},
	.probe = ak09970_probe,
};
module_i2c_driver(ak09970_driver);

MODULE_DESCRIPTION("AKM AK09970 3D Digital Hall Sensor IIO driver");
MODULE_LICENSE("GPL");
