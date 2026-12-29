// SPDX-License-Identifier: GPL-2.0
/*
 * imu_driver : SPI + IIO + sysfs + IRQ Data Ready + workqueue (etape 7a)
 */
#include <linux/module.h>
#include <linux/init.h>
#include <linux/spi/spi.h>
#include <linux/delay.h>
#include <linux/mutex.h>
#include <linux/kstrtox.h>
#include <linux/interrupt.h>
#include <linux/workqueue.h>
#include <linux/atomic.h>
#include <linux/iio/iio.h>
#include <linux/iio/sysfs.h>

#define REG_WHO_AM_I     0x00
#define REG_CTRL         0x01
#define REG_SMPLRT_DIV   0x02
#define REG_INT_ENABLE   0x03
#define REG_INT_STATUS   0x04
#define REG_THRESHOLD    0x05
#define REG_ACCEL_X_H    0x10
#define REG_GYRO_X_H     0x16

#define WHO_AM_I_VALUE   0x68
#define CMD_READ         0x80
#define CTRL_ENABLE      0x01
#define INT_DATA_READY   0x01

#define FREQ_MIN_HZ      4
#define FREQ_MAX_HZ      1000

struct imu_state {
	struct spi_device *spi;
	struct mutex lock;
	struct work_struct work;   /* travail differe (bottom half) */
	atomic_t irq_count;        /* nombre de "sonnettes" recues */
	u32 work_count;            /* nombre de mesures traitees */
};

static const int accel_scale[2] = { 0, 598 };
static const int gyro_scale[2]  = { 0, 1064 };

#define IMU_CHANNEL(_type, _axis, _reg)                                 \
{                                                                       \
	.type = _type,                                                  \
	.modified = 1,                                                  \
	.channel2 = IIO_MOD_##_axis,                                    \
	.address = _reg,                                                \
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),                   \
	.info_mask_shared_by_type = BIT(IIO_CHAN_INFO_SCALE),           \
	.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),        \
}

static const struct iio_chan_spec imu_channels[] = {
	IMU_CHANNEL(IIO_ACCEL,    X, REG_ACCEL_X_H + 0),
	IMU_CHANNEL(IIO_ACCEL,    Y, REG_ACCEL_X_H + 2),
	IMU_CHANNEL(IIO_ACCEL,    Z, REG_ACCEL_X_H + 4),
	IMU_CHANNEL(IIO_ANGL_VEL, X, REG_GYRO_X_H + 0),
	IMU_CHANNEL(IIO_ANGL_VEL, Y, REG_GYRO_X_H + 2),
	IMU_CHANNEL(IIO_ANGL_VEL, Z, REG_GYRO_X_H + 4),
};

static int imu_write_reg(struct spi_device *spi, u8 reg, u8 val)
{
	u8 buf[2] = { reg & 0x7f, val };

	return spi_write(spi, buf, 2);
}

static int imu_read_regs(struct spi_device *spi, u8 reg, u8 *data, size_t len)
{
	u8 cmd = CMD_READ | reg;

	return spi_write_then_read(spi, &cmd, 1, data, len);
}

/* ---- Interruption : handler MINIMAL (top half) ---- */
static irqreturn_t imu_irq_handler(int irq, void *dev_id)
{
	struct imu_state *st = dev_id;

	atomic_inc(&st->irq_count);
	schedule_work(&st->work);        /* on confie le vrai travail */
	return IRQ_HANDLED;
}

/* ---- Workqueue : travail differe (bottom half), peut dormir ---- */
static void imu_work_fn(struct work_struct *work)
{
	struct imu_state *st = container_of(work, struct imu_state, work);
	u8 status, raw[6];
	int ret;

	mutex_lock(&st->lock);
	ret = imu_read_regs(st->spi, REG_INT_STATUS, &status, 1);
	if (!ret && (status & INT_DATA_READY)) {
		imu_write_reg(st->spi, REG_INT_STATUS, INT_DATA_READY);
		ret = imu_read_regs(st->spi, REG_ACCEL_X_H, raw, 6);
	} else {
		ret = -EAGAIN;
	}
	mutex_unlock(&st->lock);

	if (ret)
		return;

	st->work_count++;
	if (st->work_count % 100 == 0)
		dev_info(&st->spi->dev, "Data Ready #%u : accel z=%d\n",
			 st->work_count, (s16)((raw[4] << 8) | raw[5]));
}

static int imu_read_raw(struct iio_dev *indio_dev,
			struct iio_chan_spec const *chan,
			int *val, int *val2, long mask)
{
	struct imu_state *st = iio_priv(indio_dev);
	u8 raw[2];
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		mutex_lock(&st->lock);
		ret = imu_read_regs(st->spi, chan->address, raw, 2);
		mutex_unlock(&st->lock);
		if (ret)
			return ret;
		*val = (s16)((raw[0] << 8) | raw[1]);
		return IIO_VAL_INT;

	case IIO_CHAN_INFO_SCALE:
		if (chan->type == IIO_ACCEL) {
			*val = accel_scale[0];
			*val2 = accel_scale[1];
		} else {
			*val = gyro_scale[0];
			*val2 = gyro_scale[1];
		}
		return IIO_VAL_INT_PLUS_MICRO;

	case IIO_CHAN_INFO_SAMP_FREQ:
		mutex_lock(&st->lock);
		ret = imu_read_regs(st->spi, REG_SMPLRT_DIV, raw, 1);
		mutex_unlock(&st->lock);
		if (ret)
			return ret;
		*val = 1000 / (1 + raw[0]);
		return IIO_VAL_INT;

	default:
		return -EINVAL;
	}
}

static int imu_write_raw(struct iio_dev *indio_dev,
			 struct iio_chan_spec const *chan,
			 int val, int val2, long mask)
{
	struct imu_state *st = iio_priv(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_SAMP_FREQ:
		if (val < FREQ_MIN_HZ || val > FREQ_MAX_HZ)
			return -EINVAL;
		mutex_lock(&st->lock);
		ret = imu_write_reg(st->spi, REG_SMPLRT_DIV, 1000 / val - 1);
		mutex_unlock(&st->lock);
		return ret;
	default:
		return -EINVAL;
	}
}

static ssize_t threshold_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct imu_state *st = iio_priv(indio_dev);
	u8 v;
	int ret;

	mutex_lock(&st->lock);
	ret = imu_read_regs(st->spi, REG_THRESHOLD, &v, 1);
	mutex_unlock(&st->lock);
	if (ret)
		return ret;
	return sysfs_emit(buf, "%u\n", v);
}

static ssize_t threshold_store(struct device *dev,
			       struct device_attribute *attr,
			       const char *buf, size_t len)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct imu_state *st = iio_priv(indio_dev);
	u8 v;
	int ret;

	ret = kstrtou8(buf, 10, &v);
	if (ret)
		return ret;

	mutex_lock(&st->lock);
	ret = imu_write_reg(st->spi, REG_THRESHOLD, v);
	mutex_unlock(&st->lock);
	if (ret)
		return ret;
	return len;
}

static ssize_t irq_count_show(struct device *dev,
			      struct device_attribute *attr, char *buf)
{
	struct iio_dev *indio_dev = dev_to_iio_dev(dev);
	struct imu_state *st = iio_priv(indio_dev);

	return sysfs_emit(buf, "%d\n", atomic_read(&st->irq_count));
}

static IIO_DEVICE_ATTR(threshold, 0644, threshold_show, threshold_store, 0);
static IIO_DEVICE_ATTR(irq_count, 0444, irq_count_show, NULL, 0);

static struct attribute *imu_attrs[] = {
	&iio_dev_attr_threshold.dev_attr.attr,
	&iio_dev_attr_irq_count.dev_attr.attr,
	NULL,
};

static const struct attribute_group imu_attr_group = {
	.attrs = imu_attrs,
};

static const struct iio_info imu_info = {
	.read_raw = imu_read_raw,
	.write_raw = imu_write_raw,
	.attrs = &imu_attr_group,
};

static int imu_probe(struct spi_device *spi)
{
	struct iio_dev *indio_dev;
	struct imu_state *st;
	int id, ret;

	id = spi_w8r8(spi, CMD_READ | REG_WHO_AM_I);
	if (id < 0)
		return id;
	if (id != WHO_AM_I_VALUE) {
		dev_err(&spi->dev, "WHO_AM_I invalide: 0x%02x\n", id);
		return -ENODEV;
	}

	indio_dev = devm_iio_device_alloc(&spi->dev, sizeof(*st));
	if (!indio_dev)
		return -ENOMEM;

	st = iio_priv(indio_dev);
	st->spi = spi;
	mutex_init(&st->lock);
	INIT_WORK(&st->work, imu_work_fn);
	atomic_set(&st->irq_count, 0);
	spi_set_drvdata(spi, indio_dev);

	indio_dev->name = "imu_sim";
	indio_dev->info = &imu_info;
	indio_dev->modes = INDIO_DIRECT_MODE;
	indio_dev->channels = imu_channels;
	indio_dev->num_channels = ARRAY_SIZE(imu_channels);

	/* Brancher le handler sur la ligne d'interruption du capteur */
	if (spi->irq > 0) {
		ret = devm_request_irq(&spi->dev, spi->irq, imu_irq_handler,
				       0, "imu_data_ready", st);
		if (ret) {
			dev_err(&spi->dev, "request_irq a echoue (%d)\n", ret);
			return ret;
		}
	} else {
		dev_warn(&spi->dev, "pas d'IRQ : mode lecture seule\n");
	}

	ret = imu_write_reg(spi, REG_CTRL, CTRL_ENABLE);
	if (ret)
		return ret;
	ret = imu_write_reg(spi, REG_INT_ENABLE, INT_DATA_READY);
	if (ret)
		return ret;
	msleep(30);

	ret = devm_iio_device_register(&spi->dev, indio_dev);
	if (ret)
		return ret;

	dev_info(&spi->dev, "IMU enregistre dans IIO (irq=%d)\n", spi->irq);
	return 0;
}

static void imu_remove(struct spi_device *spi)
{
	struct iio_dev *indio_dev = spi_get_drvdata(spi);
	struct imu_state *st = iio_priv(indio_dev);

	imu_write_reg(spi, REG_INT_ENABLE, 0);
	if (spi->irq > 0)
		disable_irq(spi->irq);
	cancel_work_sync(&st->work);
	imu_write_reg(spi, REG_CTRL, 0);
	dev_info(&spi->dev, "driver IMU retire\n");
}

static const struct spi_device_id imu_id[] = {
	{ "imu_sim_dev", 0 },
	{ }
};
MODULE_DEVICE_TABLE(spi, imu_id);

static struct spi_driver imu_spi_driver = {
	.driver = {
		.name = "imu_driver",
	},
	.probe = imu_probe,
	.remove = imu_remove,
	.id_table = imu_id,
};
module_spi_driver(imu_spi_driver);

MODULE_LICENSE("GPL");
MODULE_AUTHOR("Khadija Aalla");
MODULE_DESCRIPTION("Driver SPI + IIO + IRQ pour capteur IMU (simule)");
