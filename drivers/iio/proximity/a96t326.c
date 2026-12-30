// SPDX-License-Identifier: GPL-2.0-only
/*
 * ABOV A96T326 capacitive proximity (grip) sensor
 *
 * Register layout taken from the Samsung a96t3x6 driver:
 * Copyright (C) 2017 Samsung Electronics Co.Ltd
 * Author: YunJae Hwang <yjz.hwang@samsung.com>
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/cleanup.h>
#include <linux/delay.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/mod_devicetable.h>
#include <linux/module.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/regmap.h>
#include <linux/regulator/consumer.h>
#include <linux/unaligned.h>

#include <linux/iio/events.h>
#include <linux/iio/iio.h>

#define A96T326_REG_FW_VER		0x01
#define A96T326_REG_STATUS		0x07
#define A96T326_STATUS_PROX		GENMASK(5, 4)
#define A96T326_PROX_FAR		1
#define A96T326_PROX_NEAR		2
#define A96T326_REG_VENDOR_ID		0x12
#define A96T326_VENDOR_ID		0xab
#define A96T326_REG_MODEL		0x14
#define A96T326_REG_MODE		0x17	/* on: proximity only, no keys */
#define A96T326_REG_EVENT_ENABLE	0x24
#define A96T326_REG_DIFF		0x2a	/* change from the baseline, be16 */
#define A96T326_REG_NEAR_THRESHOLD	0x32	/* be16 */
#define A96T326_REG_FAR_THRESHOLD	0x34	/* be16 */
#define A96T326_REG_MAX			0x41

#define A96T326_ON			0x20
#define A96T326_OFF			0x10

#define A96T326_BOOT_MS			150

struct a96t326 {
	struct regmap *regmap;
	/* Protects events_enabled and the 16-bit threshold writes */
	struct mutex lock;
	int irq;
	bool events_enabled;
};

static const struct regmap_config a96t326_regmap_config = {
	.reg_bits = 8,
	.val_bits = 8,
	.max_register = A96T326_REG_MAX,
	/* The downstream driver never writes more than one register at a time */
	.use_single_write = true,
};

static const struct iio_event_spec a96t326_events[] = {
	{
		.type = IIO_EV_TYPE_THRESH,
		.dir = IIO_EV_DIR_RISING,
		.mask_separate = BIT(IIO_EV_INFO_VALUE),
	},
	{
		.type = IIO_EV_TYPE_THRESH,
		.dir = IIO_EV_DIR_FALLING,
		.mask_separate = BIT(IIO_EV_INFO_VALUE),
	},
	{
		.type = IIO_EV_TYPE_THRESH,
		.dir = IIO_EV_DIR_EITHER,
		.mask_separate = BIT(IIO_EV_INFO_ENABLE),
	},
};

static const struct iio_chan_spec a96t326_channels[] = {
	{
		.type = IIO_PROXIMITY,
		.indexed = 1,
		.channel = 0,
		.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),
		.event_spec = a96t326_events,
		.num_event_specs = ARRAY_SIZE(a96t326_events),
	},
};

static int a96t326_read_be16(struct a96t326 *data, unsigned int reg, int *val)
{
	u8 buf[2];
	int ret;

	ret = regmap_bulk_read(data->regmap, reg, buf, sizeof(buf));
	if (ret)
		return ret;

	*val = get_unaligned_be16(buf);

	return 0;
}

static int a96t326_read_raw(struct iio_dev *indio_dev,
			    const struct iio_chan_spec *chan,
			    int *val, int *val2, long mask)
{
	struct a96t326 *data = iio_priv(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		ret = a96t326_read_be16(data, A96T326_REG_DIFF, val);
		return ret ?: IIO_VAL_INT;
	default:
		return -EINVAL;
	}
}

static int a96t326_threshold_reg(enum iio_event_direction dir)
{
	switch (dir) {
	case IIO_EV_DIR_RISING:
		return A96T326_REG_NEAR_THRESHOLD;
	case IIO_EV_DIR_FALLING:
		return A96T326_REG_FAR_THRESHOLD;
	default:
		return -EINVAL;
	}
}

static int a96t326_read_event_value(struct iio_dev *indio_dev,
				    const struct iio_chan_spec *chan,
				    enum iio_event_type type,
				    enum iio_event_direction dir,
				    enum iio_event_info info,
				    int *val, int *val2)
{
	struct a96t326 *data = iio_priv(indio_dev);
	int reg, ret;

	reg = a96t326_threshold_reg(dir);
	if (reg < 0)
		return reg;

	guard(mutex)(&data->lock);

	ret = a96t326_read_be16(data, reg, val);
	return ret ?: IIO_VAL_INT;
}

static int a96t326_write_event_value(struct iio_dev *indio_dev,
				     const struct iio_chan_spec *chan,
				     enum iio_event_type type,
				     enum iio_event_direction dir,
				     enum iio_event_info info,
				     int val, int val2)
{
	struct a96t326 *data = iio_priv(indio_dev);
	u8 buf[2];
	int reg;

	reg = a96t326_threshold_reg(dir);
	if (reg < 0)
		return reg;

	if (val < 0 || val > U16_MAX || val2)
		return -EINVAL;

	put_unaligned_be16(val, buf);

	guard(mutex)(&data->lock);

	return regmap_bulk_write(data->regmap, reg, buf, sizeof(buf));
}

static int a96t326_read_event_config(struct iio_dev *indio_dev,
				     const struct iio_chan_spec *chan,
				     enum iio_event_type type,
				     enum iio_event_direction dir)
{
	struct a96t326 *data = iio_priv(indio_dev);

	guard(mutex)(&data->lock);

	return data->events_enabled;
}

static int a96t326_write_event_config(struct iio_dev *indio_dev,
				      const struct iio_chan_spec *chan,
				      enum iio_event_type type,
				      enum iio_event_direction dir,
				      bool state)
{
	struct a96t326 *data = iio_priv(indio_dev);
	int ret;

	guard(mutex)(&data->lock);

	if (data->events_enabled == state)
		return 0;

	ret = regmap_write(data->regmap, A96T326_REG_EVENT_ENABLE,
			   state ? A96T326_ON : A96T326_OFF);
	if (ret)
		return ret;

	/* When enabled near an object, the chip reports that at once */
	if (state)
		enable_irq(data->irq);
	else
		disable_irq(data->irq);

	data->events_enabled = state;

	return 0;
}

static const struct iio_info a96t326_info = {
	.read_raw = a96t326_read_raw,
	.read_event_value = a96t326_read_event_value,
	.write_event_value = a96t326_write_event_value,
	.read_event_config = a96t326_read_event_config,
	.write_event_config = a96t326_write_event_config,
};

static irqreturn_t a96t326_irq_thread(int irq, void *p)
{
	struct iio_dev *indio_dev = p;
	struct a96t326 *data = iio_priv(indio_dev);
	enum iio_event_direction dir;
	unsigned int status;
	int ret;

	/* Reading the status releases the interrupt line */
	ret = regmap_read(data->regmap, A96T326_REG_STATUS, &status);
	if (ret) {
		dev_err_ratelimited(regmap_get_device(data->regmap),
				    "failed to read the status: %d\n", ret);
		return IRQ_NONE;
	}

	switch (FIELD_GET(A96T326_STATUS_PROX, status)) {
	case A96T326_PROX_NEAR:
		dir = IIO_EV_DIR_RISING;
		break;
	case A96T326_PROX_FAR:
		dir = IIO_EV_DIR_FALLING;
		break;
	default:
		return IRQ_HANDLED;
	}

	iio_push_event(indio_dev,
		       IIO_UNMOD_EVENT_CODE(IIO_PROXIMITY, 0,
					    IIO_EV_TYPE_THRESH, dir),
		       iio_get_time_ns(indio_dev));

	return IRQ_HANDLED;
}

static int a96t326_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	unsigned int vendor, model, version;
	struct iio_dev *indio_dev;
	struct a96t326 *data;
	int ret;

	indio_dev = devm_iio_device_alloc(dev, sizeof(*data));
	if (!indio_dev)
		return -ENOMEM;

	data = iio_priv(indio_dev);
	data->irq = client->irq;
	i2c_set_clientdata(client, indio_dev);

	ret = devm_mutex_init(dev, &data->lock);
	if (ret)
		return ret;

	if (!client->irq)
		return dev_err_probe(dev, -EINVAL, "no interrupt\n");

	data->regmap = devm_regmap_init_i2c(client, &a96t326_regmap_config);
	if (IS_ERR(data->regmap))
		return dev_err_probe(dev, PTR_ERR(data->regmap),
				     "failed to set up the registers\n");

	ret = devm_regulator_get_enable(dev, "vdd");
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable vdd\n");

	msleep(A96T326_BOOT_MS);

	ret = regmap_read(data->regmap, A96T326_REG_VENDOR_ID, &vendor);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the vendor\n");

	if (vendor != A96T326_VENDOR_ID)
		return dev_err_probe(dev, -ENODEV, "unknown vendor %#x\n",
				     vendor);

	ret = regmap_read(data->regmap, A96T326_REG_MODEL, &model);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the model\n");

	ret = regmap_read(data->regmap, A96T326_REG_FW_VER, &version);
	if (ret)
		return dev_err_probe(dev, ret, "failed to read the version\n");

	dev_dbg(dev, "model %#x, firmware %#x\n", model, version);

	/* The boot loader or a previous driver may have left events on */
	ret = regmap_write(data->regmap, A96T326_REG_EVENT_ENABLE,
			   A96T326_OFF);
	if (ret)
		return dev_err_probe(dev, ret, "failed to disable events\n");

	indio_dev->name = "a96t326";
	indio_dev->info = &a96t326_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = a96t326_channels;
	indio_dev->num_channels = ARRAY_SIZE(a96t326_channels);

	ret = devm_request_threaded_irq(dev, client->irq, NULL,
					a96t326_irq_thread,
					IRQF_ONESHOT | IRQF_NO_AUTOEN,
					indio_dev->name, indio_dev);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request the irq\n");

	return devm_iio_device_register(dev, indio_dev);
}

static int a96t326_suspend(struct device *dev)
{
	struct a96t326 *data = iio_priv(dev_get_drvdata(dev));

	return regmap_write(data->regmap, A96T326_REG_MODE, A96T326_ON);
}

static int a96t326_resume(struct device *dev)
{
	struct a96t326 *data = iio_priv(dev_get_drvdata(dev));

	return regmap_write(data->regmap, A96T326_REG_MODE, A96T326_OFF);
}

static DEFINE_SIMPLE_DEV_PM_OPS(a96t326_pm_ops, a96t326_suspend,
				a96t326_resume);

static const struct of_device_id a96t326_of_match[] = {
	{ .compatible = "abov,a96t326" },
	{ }
};
MODULE_DEVICE_TABLE(of, a96t326_of_match);

static const struct i2c_device_id a96t326_id[] = {
	{ "a96t326" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, a96t326_id);

static struct i2c_driver a96t326_driver = {
	.driver = {
		.name = "a96t326",
		.of_match_table = a96t326_of_match,
		.pm = pm_sleep_ptr(&a96t326_pm_ops),
		.probe_type = PROBE_PREFER_ASYNCHRONOUS,
	},
	.probe = a96t326_probe,
	.id_table = a96t326_id,
};
module_i2c_driver(a96t326_driver);

MODULE_DESCRIPTION("ABOV A96T326 capacitive proximity sensor driver");
MODULE_LICENSE("GPL");
