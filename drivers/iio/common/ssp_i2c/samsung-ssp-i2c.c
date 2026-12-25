// SPDX-License-Identifier: GPL-2.0-only
/*
 * Samsung SSP sensor hub, I2C variant, as found on the Galaxy S4 (jflte)
 * and Galaxy S4 Active (jactivelte).
 *
 * The hub is an Atmel AT32UC3 microcontroller (ATUC128L5HAR) running Samsung
 * firmware. It owns the accelerometer/gyroscope (MPU6500 or K330), the
 * magnetometer (YAS532), the barometer (BMP182), the RGB light and
 * proximity sensor (CM3320/MAX88920) and the temperature/humidity sensor
 * (SHTC1), and reports their samples in frames read over I2C.
 *
 * This protocol is not the one spoken by the SPI hub that
 * drivers/iio/common/ssp_sensors handles (Galaxy Gear / rinato), so the two
 * drivers share nothing but the name.
 *
 * Based on the protocol of the downstream Samsung driver
 * (drivers/sensorhub/ssp_*.c in the GT-I9505 3.4 kernel),
 * Copyright (C) 2012 Samsung Electronics Co. Ltd.
 *
 * Handshake, as done by downstream:
 *  - mcu-int1 (MCU -> AP): high while the MCU is idle. A falling edge means
 *    the MCU has data for us.
 *  - mcu-int2 (MCU -> AP): high once the MCU is ready to take a command.
 *  - ap-int   (AP -> MCU): a short low pulse wakes the MCU before a command.
 *
 * Firmware download is not implemented: the MCU keeps its firmware in its
 * own flash, so the version left there by the stock or LineageOS kernel is
 * used as is.
 */

#include <linux/bitfield.h>
#include <linux/bits.h>
#include <linux/completion.h>
#include <linux/delay.h>
#include <linux/gpio/consumer.h>
#include <linux/i2c.h>
#include <linux/interrupt.h>
#include <linux/kernel.h>
#include <linux/module.h>
#include <linux/mod_devicetable.h>
#include <linux/mutex.h>
#include <linux/pm.h>
#include <linux/property.h>
#include <linux/regulator/consumer.h>
#include <linux/slab.h>
#include <linux/timekeeping.h>
#include <linux/unaligned.h>
#include <linux/workqueue.h>

#include <linux/iio/buffer.h>
#include <linux/iio/iio.h>
#include <linux/iio/kfifo_buf.h>

#define SSP_DEVICE_ID			0x55
#define SSP_BOOTLOADER_ADDR		0x26

/* Commands, AP -> MCU */
#define SSP_MSG_WHOAMI			0x0f
#define SSP_MSG_FIRMWARE_REV		0xf0
#define SSP_MSG_SENSOR_FORMATION	0xf1
#define SSP_MSG_PROX_THRESHOLDS		0xf2
#define SSP_MSG_SENSOR_SCANNING		0xf4
#define SSP_MSG_INST_SENSOR_ADD		0xa1
#define SSP_MSG_INST_SENSOR_REMOVE	0xa2
#define SSP_MSG_INST_CHANGE_DELAY	0xa4
#define SSP_MSG_STATUS_RESUME		0xd3
#define SSP_MSG_STATUS_SUSPEND		0xd4
#define SSP_MSG_RTS			0xc4	/* MCU: ready to send */
#define SSP_MSG_STT			0xc8	/* MCU: large library data */
#define SSP_MSG_SRM			0xca	/* AP: start to read message */
#define SSP_MSG_SSM			0xcb	/* AP: start to send message */
#define SSP_MSG_SSD			0xce	/* AP: ask for data type/length */
#define SSP_MSG_NO_DATA			0xcf

#define SSP_ACK				0x80

/* Frame records, MCU -> AP */
#define SSP_FRAME_BYPASS_DATA		0x00
#define SSP_FRAME_LIBRARY_DATA		0x01
#define SSP_FRAME_SELFTEST_DATA		0x02
#define SSP_FRAME_DEBUG_DATA		0x03

#define SSP_RETRIES			3
#define SSP_WAIT_STEP_MS		5
#define SSP_WAIT_STEPS			200	/* 1 s, as downstream */
#define SSP_RESET_SETTLE_MS		3000
#define SSP_ONESHOT_TIMEOUT_MS		1000

/* Reflected light at which something is near, and far again, as downstream */
#define SSP_PROX_NEAR			60
#define SSP_PROX_FAR			45

/* Time for userspace to take over a proximity report that woke the system */
#define SSP_PROX_AWAKE_MS		500

enum ssp_sensor_type {
	SSP_ACCEL = 0,
	SSP_GYRO,
	SSP_MAGN,
	SSP_PRESSURE,
	SSP_GESTURE,
	SSP_PROX,
	SSP_TEMP_HUMIDITY,
	SSP_LIGHT,
	SSP_PROX_RAW,
	SSP_MAGN_RAW,
	SSP_ORIENTATION,
	SSP_SIG_MOTION,
	SSP_STEP_DETECTOR,
	SSP_STEP_COUNTER,
	SSP_SENSOR_MAX,
};

/* Payload length of a bypass data record, per sensor type. */
static const u8 ssp_payload_len[SSP_SENSOR_MAX] = {
	[SSP_ACCEL]		= 6,
	[SSP_GYRO]		= 6,
	[SSP_MAGN]		= 6,
	[SSP_PRESSURE]		= 5,
	[SSP_GESTURE]		= 18,
	[SSP_PROX]		= 2,
	[SSP_TEMP_HUMIDITY]	= 5,
	[SSP_LIGHT]		= 8,
	[SSP_PROX_RAW]		= 1,
	[SSP_MAGN_RAW]		= 6,
	[SSP_SIG_MOTION]	= 1,
	[SSP_STEP_DETECTOR]	= 1,
	[SSP_STEP_COUNTER]	= 4,
};

/* Payload length of a self-test record, per factory test type. */
static const u8 ssp_selftest_len[] = {
	1,	/* accel */
	36,	/* gyro */
	26,	/* magn */
	1,	/* pressure */
	5,	/* mcu */
	2,	/* gyro temp */
	1,	/* gyro dps */
	64,	/* mcu sleep */
	4,	/* gesture */
	1,	/* temp/humidity crc */
};

/* Sampling periods the firmware knows, and the code it wants for each. */
static const struct {
	int hz;
	u8 ms;
	u8 cmd;
} ssp_rates[] = {
	{ 100, 10, 0 },
	{ 50, 20, 1 },
	{ 15, 66, 2 },
	{ 5, 200, 3 },
};

#define SSP_MAX_CHANNELS		4

struct ssp_hub;

struct ssp_sensor {
	struct ssp_hub *hub;
	enum ssp_sensor_type type;
	struct iio_dev *indio_dev;
	unsigned int rate;		/* index in ssp_rates */
	struct completion sample_done;
	bool streaming;			/* the buffer takes samples */
	s32 last[SSP_MAX_CHANNELS];
	struct {
		s32 val[SSP_MAX_CHANNELS];
		aligned_s64 ts;
	} scan;
};

struct ssp_hub {
	struct i2c_client *client;
	struct device *dev;
	struct gpio_desc *mcu_int1;
	struct gpio_desc *mcu_int2;
	struct gpio_desc *ap_int;
	struct gpio_desc *reset;
	struct regulator_bulk_data supplies[3];
	struct work_struct start_work;
	bool powered;
	bool running;			/* irq requested, sensors registered */
	bool irq_wake;			/* irq wakes the system from this suspend */
	int irq;

	/* Serializes the commands to the MCU. */
	struct mutex lock;
	/*
	 * Held during a transfer and while samples are handed out, but never
	 * while waiting for the MCU: it takes no command before the interrupt
	 * thread has read what it has to report.
	 */
	struct mutex io_lock;
	u16 present;			/* sensors the MCU found */
	u16 enabled;
	u8 accel_position;
	u8 mag_position;

	struct ssp_sensor *sensors[SSP_SENSOR_MAX];
};

/* ------------------------------------------------------------------ */
/* Transport                                                          */
/* ------------------------------------------------------------------ */

static int ssp_wait_gpio_high(struct ssp_hub *hub, struct gpio_desc *gpio)
{
	int i;

	for (i = 0; i < SSP_WAIT_STEPS; i++) {
		if (gpiod_get_value_cansleep(gpio) > 0)
			return 0;
		msleep(SSP_WAIT_STEP_MS);
	}

	return -ETIMEDOUT;
}

/* Wake the MCU up and wait until it can take a command. */
static int ssp_wakeup(struct ssp_hub *hub)
{
	int ret;

	ret = ssp_wait_gpio_high(hub, hub->mcu_int1);
	if (ret)
		dev_warn(hub->dev, "MCU stays busy\n");

	gpiod_set_value_cansleep(hub->ap_int, 0);
	udelay(20);
	gpiod_set_value_cansleep(hub->ap_int, 1);

	ret = ssp_wait_gpio_high(hub, hub->mcu_int2);
	if (ret)
		dev_warn(hub->dev, "MCU did not wake up\n");

	/* Downstream goes on regardless; so do we. */
	return 0;
}

static int ssp_xfer_locked(struct ssp_hub *hub, const void *tx, u16 tx_len,
			   void *rx, u16 rx_len)
{
	struct i2c_msg msgs[] = {
		{
			.addr = hub->client->addr,
			.flags = 0,
			.len = tx_len,
			.buf = (u8 *)tx,
		}, {
			.addr = hub->client->addr,
			.flags = I2C_M_RD,
			.len = rx_len,
			.buf = rx,
		},
	};
	int ret;

	lockdep_assert_held(&hub->io_lock);

	ret = i2c_transfer(hub->client->adapter, msgs, ARRAY_SIZE(msgs));
	if (ret == ARRAY_SIZE(msgs))
		return 0;

	return ret < 0 ? ret : -EIO;
}

static int ssp_xfer(struct ssp_hub *hub, const void *tx, u16 tx_len,
		    void *rx, u16 rx_len, int retries)
{
	int ret;

	do {
		mutex_lock(&hub->io_lock);
		ret = ssp_xfer_locked(hub, tx, tx_len, rx, rx_len);
		mutex_unlock(&hub->io_lock);
		if (!ret)
			return 0;
		if (retries)
			msleep(10);
	} while (retries--);

	return ret;
}

/* Send a command that the MCU answers with a single ACK byte. */
static int ssp_cmd_ack(struct ssp_hub *hub, const u8 *tx, u16 len)
{
	int ret, i;
	u8 ack;

	for (i = 0; i <= SSP_RETRIES; i++) {
		ssp_wakeup(hub);
		ret = ssp_xfer(hub, tx, len, &ack, 1, SSP_RETRIES);
		if (ret)
			return ret;
		if (ack == SSP_ACK)
			return 0;
		msleep(10);
	}

	dev_err(hub->dev, "command %#04x not acknowledged (%#04x)\n",
		tx[0], ack);
	return -EIO;
}

static int ssp_instruction(struct ssp_hub *hub, u8 inst,
			   enum ssp_sensor_type type, unsigned int rate)
{
	u8 buf[6] = {
		SSP_MSG_SSM,
		sizeof(buf),
		inst,
		type,
		ssp_rates[rate].cmd,
		ssp_rates[rate].ms,
	};

	return ssp_cmd_ack(hub, buf, sizeof(buf));
}

/* ------------------------------------------------------------------ */
/* Incoming data                                                      */
/* ------------------------------------------------------------------ */

static void ssp_report(struct ssp_hub *hub, enum ssp_sensor_type type,
		       const u8 *p, s64 ts)
{
	struct ssp_sensor *s = hub->sensors[type];
	s32 v[SSP_MAX_CHANNELS] = { };

	if (!s)
		return;

	switch (type) {
	case SSP_ACCEL:
	case SSP_GYRO:
	case SSP_MAGN:
		v[0] = (s16)get_unaligned_be16(p);
		v[1] = (s16)get_unaligned_be16(p + 2);
		v[2] = (s16)get_unaligned_be16(p + 4);
		break;
	case SSP_PRESSURE:
		v[0] = get_unaligned_be24(p);
		v[1] = (s16)get_unaligned_be16(p + 3);
		break;
	case SSP_LIGHT:
		v[0] = get_unaligned_be16(p);
		v[1] = get_unaligned_be16(p + 2);
		v[2] = get_unaligned_be16(p + 4);
		v[3] = get_unaligned_be16(p + 6);
		break;
	case SSP_PROX:
		/* p[0]: near flag, p[1]: raw reading. */
		v[0] = p[1];
		v[1] = p[0];
		pm_wakeup_event(hub->dev, SSP_PROX_AWAKE_MS);
		break;
	case SSP_TEMP_HUMIDITY:
		v[0] = (s16)get_unaligned_be16(p);
		v[1] = (s16)get_unaligned_be16(p + 2);
		break;
	default:
		return;
	}

	memcpy(s->last, v, sizeof(v));
	complete(&s->sample_done);

	if (s->streaming) {
		memcpy(s->scan.val, v, sizeof(v));
		iio_push_to_buffers_with_ts(s->indio_dev, &s->scan,
					    sizeof(s->scan), ts);
	}
}

static void ssp_parse_frame(struct ssp_hub *hub, const u8 *f, int len, s64 ts)
{
	int i = 0;

	while (i < len) {
		u8 kind = f[i++];
		u8 type, n;

		switch (kind) {
		case SSP_FRAME_BYPASS_DATA:
			if (i >= len)
				return;
			type = f[i++];
			if (type >= SSP_SENSOR_MAX || !ssp_payload_len[type]) {
				dev_dbg(hub->dev, "bad sensor %u in frame\n", type);
				return;
			}
			n = ssp_payload_len[type];
			if (i + n > len)
				return;
			ssp_report(hub, type, &f[i], ts);
			i += n;
			break;
		case SSP_FRAME_SELFTEST_DATA:
			if (i >= len)
				return;
			type = f[i++];
			if (type >= ARRAY_SIZE(ssp_selftest_len))
				return;
			i += ssp_selftest_len[type];
			break;
		case SSP_FRAME_DEBUG_DATA:
			if (i >= len)
				return;
			n = f[i];
			if (!n || i + 1 + n > len)
				return;
			dev_dbg(hub->dev, "MCU: %.*s\n", n - 1, &f[i + 1]);
			i += n + 1;
			break;
		case SSP_FRAME_LIBRARY_DATA:
			/* Only sent to the Samsung sensor library; not used. */
			return;
		default:
			/* Downstream skips unknown bytes one at a time. */
			break;
		}
	}
}

static irqreturn_t ssp_irq_thread(int irq, void *dev_id)
{
	struct ssp_hub *hub = dev_id;
	s64 ts = ktime_get_boottime_ns();
	u8 cmd = SSP_MSG_SSD;
	u8 hdr[2];
	u8 *frame;
	int ret;

	mutex_lock(&hub->io_lock);

	ret = ssp_xfer_locked(hub, &cmd, 1, hdr, sizeof(hdr));
	if (ret) {
		dev_dbg(hub->dev, "SSD failed: %d\n", ret);
		goto out;
	}

	switch (hdr[0]) {
	case SSP_MSG_RTS:
		if (!hdr[1])
			break;
		frame = kmalloc(hdr[1], GFP_KERNEL);
		if (!frame)
			break;
		cmd = SSP_MSG_SRM;
		ret = ssp_xfer_locked(hub, &cmd, 1, frame, hdr[1]);
		if (!ret)
			ssp_parse_frame(hub, frame, hdr[1], ts);
		kfree(frame);
		break;
	case SSP_MSG_STT:
		dev_dbg(hub->dev, "ignoring library data\n");
		break;
	case SSP_MSG_NO_DATA:
		break;
	default:
		dev_dbg(hub->dev, "unexpected SSD reply %#04x %#04x\n",
			hdr[0], hdr[1]);
		break;
	}

out:
	mutex_unlock(&hub->io_lock);
	return IRQ_HANDLED;
}

/* ------------------------------------------------------------------ */
/* Sensor control                                                     */
/* ------------------------------------------------------------------ */

/* The MCU has no thresholds of its own and stays silent without them. */
static void ssp_prox_setup(struct ssp_sensor *s)
{
	static const u8 cmd[] = {
		SSP_MSG_PROX_THRESHOLDS, SSP_PROX_NEAR, SSP_PROX_FAR,
	};

	/* Nothing near until the MCU says so. */
	mutex_lock(&s->hub->io_lock);
	memset(s->last, 0, sizeof(s->last));
	mutex_unlock(&s->hub->io_lock);

	if (ssp_cmd_ack(s->hub, cmd, sizeof(cmd)))
		dev_warn(s->hub->dev, "proximity thresholds not accepted\n");
}

static int ssp_sensor_set_enabled(struct ssp_sensor *s, bool on)
{
	struct ssp_hub *hub = s->hub;
	u16 bit = BIT(s->type);
	int ret = 0;

	mutex_lock(&hub->lock);
	if (on && !(hub->enabled & bit)) {
		reinit_completion(&s->sample_done);
		ret = ssp_instruction(hub, SSP_MSG_INST_SENSOR_ADD, s->type,
				      s->rate);
		if (!ret) {
			hub->enabled |= bit;
			if (s->type == SSP_PROX)
				ssp_prox_setup(s);
		}
	} else if (!on && (hub->enabled & bit)) {
		ret = ssp_instruction(hub, SSP_MSG_INST_SENSOR_REMOVE, s->type,
				      s->rate);
		hub->enabled &= ~bit;
	}
	mutex_unlock(&hub->lock);

	return ret;
}

static int ssp_sensor_set_rate(struct ssp_sensor *s, unsigned int rate)
{
	struct ssp_hub *hub = s->hub;
	int ret = 0;

	mutex_lock(&hub->lock);
	if (s->rate != rate && (hub->enabled & BIT(s->type)))
		ret = ssp_instruction(hub, SSP_MSG_INST_CHANGE_DELAY, s->type,
				      rate);
	if (!ret)
		s->rate = rate;
	mutex_unlock(&hub->lock);

	return ret;
}

/* ------------------------------------------------------------------ */
/* IIO                                                                */
/* ------------------------------------------------------------------ */

#define SSP_SCAN_TYPE {				\
	.sign = 's',				\
	.realbits = 32,				\
	.storagebits = 32,			\
	.endianness = IIO_CPU,			\
}

#define SSP_CHAN(_type, _mod, _idx, _scale) {			\
	.type = (_type),					\
	.modified = (_mod) ? 1 : 0,				\
	.channel2 = (_mod),					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),		\
	.info_mask_shared_by_type = (_scale),			\
	.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
	.info_mask_shared_by_all_available =			\
		BIT(IIO_CHAN_INFO_SAMP_FREQ),			\
	.scan_index = (_idx),					\
	.scan_type = SSP_SCAN_TYPE,				\
}

#define SSP_SCALE	BIT(IIO_CHAN_INFO_SCALE)

static const struct iio_chan_spec ssp_accel_channels[] = {
	SSP_CHAN(IIO_ACCEL, IIO_MOD_X, 0, SSP_SCALE),
	SSP_CHAN(IIO_ACCEL, IIO_MOD_Y, 1, SSP_SCALE),
	SSP_CHAN(IIO_ACCEL, IIO_MOD_Z, 2, SSP_SCALE),
	IIO_CHAN_SOFT_TIMESTAMP(3),
};

static const struct iio_chan_spec ssp_gyro_channels[] = {
	SSP_CHAN(IIO_ANGL_VEL, IIO_MOD_X, 0, SSP_SCALE),
	SSP_CHAN(IIO_ANGL_VEL, IIO_MOD_Y, 1, SSP_SCALE),
	SSP_CHAN(IIO_ANGL_VEL, IIO_MOD_Z, 2, SSP_SCALE),
	IIO_CHAN_SOFT_TIMESTAMP(3),
};

static const struct iio_chan_spec ssp_magn_channels[] = {
	SSP_CHAN(IIO_MAGN, IIO_MOD_X, 0, SSP_SCALE),
	SSP_CHAN(IIO_MAGN, IIO_MOD_Y, 1, SSP_SCALE),
	SSP_CHAN(IIO_MAGN, IIO_MOD_Z, 2, SSP_SCALE),
	IIO_CHAN_SOFT_TIMESTAMP(3),
};

static const struct iio_chan_spec ssp_pressure_channels[] = {
	SSP_CHAN(IIO_PRESSURE, 0, 0, SSP_SCALE),
	SSP_CHAN(IIO_TEMP, 0, 1, SSP_SCALE),
	IIO_CHAN_SOFT_TIMESTAMP(2),
};

static const struct iio_chan_spec ssp_light_channels[] = {
	SSP_CHAN(IIO_INTENSITY, IIO_MOD_LIGHT_RED, 0, 0),
	SSP_CHAN(IIO_INTENSITY, IIO_MOD_LIGHT_GREEN, 1, 0),
	SSP_CHAN(IIO_INTENSITY, IIO_MOD_LIGHT_BLUE, 2, 0),
	SSP_CHAN(IIO_INTENSITY, IIO_MOD_LIGHT_CLEAR, 3, 0),
	IIO_CHAN_SOFT_TIMESTAMP(4),
};

/*
 * The MCU compares the reading with the thresholds itself and reports only
 * when the outcome changes: 1 = something is near.
 */
#define SSP_PROX_CHAN(_idx) {					\
	.type = IIO_PROXIMITY,					\
	.indexed = 1,						\
	.channel = (_idx),					\
	.info_mask_separate = BIT(IIO_CHAN_INFO_RAW),		\
	.info_mask_shared_by_all = BIT(IIO_CHAN_INFO_SAMP_FREQ),	\
	.info_mask_shared_by_all_available =			\
		BIT(IIO_CHAN_INFO_SAMP_FREQ),			\
	.scan_index = (_idx),					\
	.scan_type = SSP_SCAN_TYPE,				\
}

static const struct iio_chan_spec ssp_prox_channels[] = {
	SSP_PROX_CHAN(0),	/* reading */
	SSP_PROX_CHAN(1),	/* near */
	IIO_CHAN_SOFT_TIMESTAMP(2),
};

static const struct iio_chan_spec ssp_humidity_channels[] = {
	SSP_CHAN(IIO_TEMP, 0, 0, SSP_SCALE),
	SSP_CHAN(IIO_HUMIDITYRELATIVE, 0, 1, SSP_SCALE),
	IIO_CHAN_SOFT_TIMESTAMP(2),
};

static const struct ssp_sensor_desc {
	enum ssp_sensor_type type;
	const char *name;
	const struct iio_chan_spec *channels;
	int num_channels;
} ssp_sensor_descs[] = {
	{ SSP_ACCEL, "ssp-accel", ssp_accel_channels,
	  ARRAY_SIZE(ssp_accel_channels) },
	{ SSP_GYRO, "ssp-gyro", ssp_gyro_channels,
	  ARRAY_SIZE(ssp_gyro_channels) },
	{ SSP_MAGN, "ssp-magn", ssp_magn_channels,
	  ARRAY_SIZE(ssp_magn_channels) },
	{ SSP_PRESSURE, "ssp-pressure", ssp_pressure_channels,
	  ARRAY_SIZE(ssp_pressure_channels) },
	{ SSP_LIGHT, "ssp-light", ssp_light_channels,
	  ARRAY_SIZE(ssp_light_channels) },
	{ SSP_PROX, "ssp-proximity", ssp_prox_channels,
	  ARRAY_SIZE(ssp_prox_channels) },
	{ SSP_TEMP_HUMIDITY, "ssp-humidity", ssp_humidity_channels,
	  ARRAY_SIZE(ssp_humidity_channels) },
};

static int ssp_read_oneshot(struct ssp_sensor *s, int idx, int *val)
{
	struct ssp_hub *hub = s->hub;
	bool was_on;
	long left;
	int ret;

	mutex_lock(&hub->lock);
	was_on = hub->enabled & BIT(s->type);
	mutex_unlock(&hub->lock);

	if (!was_on) {
		ret = ssp_sensor_set_enabled(s, true);
		if (ret)
			return ret;
	} else {
		reinit_completion(&s->sample_done);
	}

	left = wait_for_completion_interruptible_timeout(&s->sample_done,
				msecs_to_jiffies(SSP_ONESHOT_TIMEOUT_MS));

	if (!was_on)
		ssp_sensor_set_enabled(s, false);

	if (left < 0)
		return left;
	/* No report from the proximity sensor means no change. */
	if (!left && s->type != SSP_PROX)
		return -ETIMEDOUT;

	*val = s->last[idx];
	return IIO_VAL_INT;
}

static int ssp_read_raw(struct iio_dev *indio_dev,
			struct iio_chan_spec const *chan,
			int *val, int *val2, long mask)
{
	struct ssp_sensor *s = iio_priv(indio_dev);
	int ret;

	switch (mask) {
	case IIO_CHAN_INFO_RAW:
		if (!iio_device_claim_direct(indio_dev))
			return -EBUSY;
		ret = ssp_read_oneshot(s, chan->scan_index, val);
		iio_device_release_direct(indio_dev);
		return ret;

	case IIO_CHAN_INFO_SCALE:
		switch (chan->type) {
		case IIO_ACCEL:
			/* 16384 LSB/g, as MAX_ACCEL_1G downstream. */
			*val = 0;
			*val2 = 598550;		/* 9.80665 / 16384 m/s^2 */
			return IIO_VAL_INT_PLUS_NANO;
		case IIO_ANGL_VEL:
			/*
			 * The firmware runs the gyroscope at +-500 dps
			 * (GYROSCOPE_DPS500 downstream), and the stock
			 * userspace counts 17.5 mdps per LSB for it.
			 */
			*val = 0;
			*val2 = 305433;		/* 0.0175 * pi / 180 rad/s */
			return IIO_VAL_INT_PLUS_NANO;
		case IIO_MAGN:
			*val = 0;
			*val2 = 1000;		/* 0.1 uT in Gauss */
			return IIO_VAL_INT_PLUS_MICRO;
		case IIO_PRESSURE:
			*val = 0;
			*val2 = 1000;		/* 1 Pa in kPa */
			return IIO_VAL_INT_PLUS_MICRO;
		case IIO_TEMP:
		case IIO_HUMIDITYRELATIVE:
			*val = 10;		/* 0.01 degC, 0.01 % */
			return IIO_VAL_INT;
		default:
			return -EINVAL;
		}

	case IIO_CHAN_INFO_SAMP_FREQ:
		*val = ssp_rates[s->rate].hz;
		return IIO_VAL_INT;

	default:
		return -EINVAL;
	}
}

static const int ssp_freq_avail[] = { 5, 15, 50, 100 };

static int ssp_read_avail(struct iio_dev *indio_dev,
			  struct iio_chan_spec const *chan,
			  const int **vals, int *type, int *length, long mask)
{
	if (mask != IIO_CHAN_INFO_SAMP_FREQ)
		return -EINVAL;

	*vals = ssp_freq_avail;
	*type = IIO_VAL_INT;
	*length = ARRAY_SIZE(ssp_freq_avail);
	return IIO_AVAIL_LIST;
}

static int ssp_write_raw(struct iio_dev *indio_dev,
			 struct iio_chan_spec const *chan,
			 int val, int val2, long mask)
{
	struct ssp_sensor *s = iio_priv(indio_dev);
	unsigned int i;

	if (mask != IIO_CHAN_INFO_SAMP_FREQ)
		return -EINVAL;

	/* Pick the slowest rate that is at least as fast as asked. */
	for (i = ARRAY_SIZE(ssp_rates); i-- > 0; )
		if (ssp_rates[i].hz >= val)
			return ssp_sensor_set_rate(s, i);

	return ssp_sensor_set_rate(s, 0);
}

static const struct iio_info ssp_iio_info = {
	.read_raw = ssp_read_raw,
	.read_avail = ssp_read_avail,
	.write_raw = ssp_write_raw,
};

static void ssp_set_streaming(struct ssp_sensor *s, bool on)
{
	mutex_lock(&s->hub->io_lock);
	s->streaming = on;
	mutex_unlock(&s->hub->io_lock);
}

static int ssp_buffer_preenable(struct iio_dev *indio_dev)
{
	struct ssp_sensor *s = iio_priv(indio_dev);
	int ret;

	/* Before the command: the proximity sensor may report only once. */
	ssp_set_streaming(s, true);
	ret = ssp_sensor_set_enabled(s, true);
	if (ret)
		ssp_set_streaming(s, false);

	return ret;
}

static int ssp_buffer_predisable(struct iio_dev *indio_dev)
{
	/* The core takes the buffer away next. */
	ssp_set_streaming(iio_priv(indio_dev), false);
	return 0;
}

static int ssp_buffer_postdisable(struct iio_dev *indio_dev)
{
	return ssp_sensor_set_enabled(iio_priv(indio_dev), false);
}

static const struct iio_buffer_setup_ops ssp_buffer_ops = {
	.preenable = ssp_buffer_preenable,
	.predisable = ssp_buffer_predisable,
	.postdisable = ssp_buffer_postdisable,
};

static int ssp_register_sensor(struct ssp_hub *hub,
			       const struct ssp_sensor_desc *desc)
{
	struct iio_dev *indio_dev;
	struct ssp_sensor *s;
	int ret;

	indio_dev = devm_iio_device_alloc(hub->dev, sizeof(*s));
	if (!indio_dev)
		return -ENOMEM;

	s = iio_priv(indio_dev);
	s->hub = hub;
	s->type = desc->type;
	s->indio_dev = indio_dev;
	s->rate = ARRAY_SIZE(ssp_rates) - 1;	/* 5 Hz */
	init_completion(&s->sample_done);

	indio_dev->name = desc->name;
	indio_dev->info = &ssp_iio_info;
	indio_dev->channels = desc->channels;
	indio_dev->num_channels = desc->num_channels;
	indio_dev->modes = INDIO_DIRECT_MODE;

	ret = devm_iio_kfifo_buffer_setup(hub->dev, indio_dev,
					  &ssp_buffer_ops);
	if (ret)
		return ret;

	hub->sensors[desc->type] = s;

	ret = devm_iio_device_register(hub->dev, indio_dev);
	if (ret) {
		hub->sensors[desc->type] = NULL;
		return ret;
	}

	return 0;
}

/* ------------------------------------------------------------------ */
/* Bring-up                                                           */
/* ------------------------------------------------------------------ */

static void ssp_reset_mcu(struct ssp_hub *hub)
{
	struct i2c_client *bl;
	u8 buf[2] = { };

	gpiod_set_value_cansleep(hub->reset, 1);
	udelay(10);
	gpiod_set_value_cansleep(hub->reset, 0);
	msleep(50);

	/*
	 * Downstream pokes the bootloader address right after reset; the
	 * bootloader then starts the application. It is fine for nobody to
	 * answer.
	 */
	bl = i2c_new_dummy_device(hub->client->adapter, SSP_BOOTLOADER_ADDR);
	if (!IS_ERR(bl)) {
		if (i2c_master_send(bl, buf, sizeof(buf)) == sizeof(buf))
			dev_info(hub->dev, "MCU is in its bootloader\n");
		i2c_unregister_device(bl);
	}
}

static int ssp_read_firmware_rev(struct ssp_hub *hub, u32 *rev)
{
	u8 cmd = SSP_MSG_FIRMWARE_REV;
	u8 buf[3];
	int ret;

	ret = ssp_xfer(hub, &cmd, 1, buf, sizeof(buf), 0);
	if (ret)
		return ret;

	*rev = get_unaligned_be24(buf);
	return 0;
}

static int ssp_init_mcu(struct ssp_hub *hub)
{
	u8 formation[5] = {
		SSP_MSG_SENSOR_FORMATION,
		hub->accel_position,	/* accelerometer */
		hub->accel_position,	/* gyroscope, same chip */
		hub->mag_position,
		0,
	};
	u8 cmd, scan[2];
	int ret;

	ssp_wakeup(hub);
	ret = i2c_smbus_read_byte_data(hub->client, SSP_MSG_WHOAMI);
	if (ret < 0)
		return ret;
	if (ret != SSP_DEVICE_ID) {
		dev_err(hub->dev, "unknown MCU id %#04x\n", ret);
		return -ENODEV;
	}

	ret = ssp_cmd_ack(hub, formation, sizeof(formation));
	if (ret)
		return ret;

	ssp_wakeup(hub);
	cmd = SSP_MSG_SENSOR_SCANNING;
	ret = ssp_xfer(hub, &cmd, 1, scan, sizeof(scan), SSP_RETRIES);
	if (ret)
		return ret;

	hub->present = get_unaligned_be16(scan);
	if (!hub->present)
		return -EIO;

	return 0;
}

static void ssp_power_off(void *data)
{
	struct ssp_hub *hub = data;

	if (!hub->powered)
		return;

	gpiod_set_value_cansleep(hub->reset, 1);
	regulator_bulk_disable(ARRAY_SIZE(hub->supplies), hub->supplies);
	hub->powered = false;
}

/*
 * The MCU looks for its sensors once, when it comes out of reset. So hold it in
 * reset until all supplies are up, as downstream does.
 */
static int ssp_power_on(struct ssp_hub *hub)
{
	int ret;

	gpiod_set_value_cansleep(hub->reset, 1);
	ret = regulator_bulk_enable(ARRAY_SIZE(hub->supplies), hub->supplies);
	if (ret)
		return ret;

	hub->powered = true;
	usleep_range(1000, 2000);
	gpiod_set_value_cansleep(hub->reset, 0);

	return 0;
}

static int ssp_start(struct ssp_hub *hub)
{
	struct i2c_client *client = hub->client;
	struct device *dev = hub->dev;
	unsigned int i;
	u32 rev = 0;
	int ret;

	ret = ssp_power_on(hub);
	if (ret)
		return dev_err_probe(dev, ret, "failed to enable supplies\n");

	msleep(SSP_RESET_SETTLE_MS);

	/* As downstream: a firmware that does not answer gets a reset. */
	if (ssp_read_firmware_rev(hub, &rev) || !rev || rev == 0xffffff) {
		ssp_reset_mcu(hub);
		msleep(SSP_RESET_SETTLE_MS);
		ret = ssp_read_firmware_rev(hub, &rev);
		if (ret || !rev || rev == 0xffffff)
			return dev_err_probe(dev, ret ?: -ENODEV,
				"no firmware on the MCU, flash it from Android first\n");
	}

	ret = ssp_init_mcu(hub);
	if (ret) {
		ssp_reset_mcu(hub);
		msleep(SSP_RESET_SETTLE_MS);
		ret = ssp_init_mcu(hub);
		if (ret)
			return dev_err_probe(dev, ret, "MCU init failed\n");
	}

	dev_info(dev, "firmware %u, sensors %#06x\n", rev, hub->present);

	for (i = 0; i < ARRAY_SIZE(ssp_sensor_descs); i++) {
		const struct ssp_sensor_desc *desc = &ssp_sensor_descs[i];

		if (!(hub->present & BIT(desc->type)))
			continue;

		ret = ssp_register_sensor(hub, desc);
		if (ret)
			return dev_err_probe(dev, ret, "failed to register %s\n",
					     desc->name);
	}

	hub->irq = client->irq > 0 ? client->irq : gpiod_to_irq(hub->mcu_int1);
	if (hub->irq < 0)
		return dev_err_probe(dev, hub->irq, "no interrupt\n");

	ret = devm_request_threaded_irq(dev, hub->irq, NULL, ssp_irq_thread,
					IRQF_TRIGGER_FALLING | IRQF_ONESHOT,
					dev_name(dev), hub);
	if (ret)
		return dev_err_probe(dev, ret, "failed to request irq\n");

	/* The edge of a message that came before this point is lost. */
	if (!gpiod_get_value_cansleep(hub->mcu_int1))
		irq_wake_thread(hub->irq, hub);

	hub->running = true;
	return 0;
}

static void ssp_start_work(struct work_struct *work)
{
	struct ssp_hub *hub = container_of(work, struct ssp_hub, start_work);

	if (ssp_start(hub))
		ssp_power_off(hub);
}

static int ssp_probe(struct i2c_client *client)
{
	struct device *dev = &client->dev;
	struct ssp_hub *hub;
	u32 val;
	int ret;

	hub = devm_kzalloc(dev, sizeof(*hub), GFP_KERNEL);
	if (!hub)
		return -ENOMEM;

	hub->client = client;
	hub->dev = dev;
	i2c_set_clientdata(client, hub);

	ret = devm_mutex_init(dev, &hub->lock);
	if (ret)
		return ret;

	ret = devm_mutex_init(dev, &hub->io_lock);
	if (ret)
		return ret;

	/*
	 * Mounting codes the firmware wants for the accelerometer and the
	 * magnetometer. They depend on the board revision downstream.
	 */
	if (!device_property_read_u32(dev, "samsung,accel-position", &val))
		hub->accel_position = val;
	if (!device_property_read_u32(dev, "samsung,mag-position", &val))
		hub->mag_position = val;

	hub->supplies[0].supply = "vdd";
	hub->supplies[1].supply = "vio";
	hub->supplies[2].supply = "vgesture";
	ret = devm_regulator_bulk_get(dev, ARRAY_SIZE(hub->supplies),
				      hub->supplies);
	if (ret)
		return dev_err_probe(dev, ret, "failed to get supplies\n");

	hub->mcu_int1 = devm_gpiod_get(dev, "mcu-int1", GPIOD_IN);
	if (IS_ERR(hub->mcu_int1))
		return dev_err_probe(dev, PTR_ERR(hub->mcu_int1),
				     "failed to get mcu-int1\n");

	hub->mcu_int2 = devm_gpiod_get(dev, "mcu-int2", GPIOD_IN);
	if (IS_ERR(hub->mcu_int2))
		return dev_err_probe(dev, PTR_ERR(hub->mcu_int2),
				     "failed to get mcu-int2\n");

	hub->ap_int = devm_gpiod_get(dev, "ap-int", GPIOD_OUT_HIGH);
	if (IS_ERR(hub->ap_int))
		return dev_err_probe(dev, PTR_ERR(hub->ap_int),
				     "failed to get ap-int\n");

	hub->reset = devm_gpiod_get(dev, "reset", GPIOD_OUT_HIGH);
	if (IS_ERR(hub->reset))
		return dev_err_probe(dev, PTR_ERR(hub->reset),
				     "failed to get reset\n");

	ret = devm_add_action_or_reset(dev, ssp_power_off, hub);
	if (ret)
		return ret;

	ret = devm_device_init_wakeup(dev);
	if (ret)
		return ret;

	/* The MCU needs seconds to start: do not hold up the boot for it. */
	INIT_WORK(&hub->start_work, ssp_start_work);
	queue_work(system_long_wq, &hub->start_work);

	return 0;
}

static void ssp_remove(struct i2c_client *client)
{
	struct ssp_hub *hub = i2c_get_clientdata(client);

	cancel_work_sync(&hub->start_work);
}

static int ssp_suspend(struct device *dev)
{
	struct ssp_hub *hub = dev_get_drvdata(dev);
	u8 cmd = SSP_MSG_STATUS_SUSPEND;
	int ret;

	flush_work(&hub->start_work);
	if (!hub->running)
		return 0;

	mutex_lock(&hub->lock);
	ret = ssp_cmd_ack(hub, &cmd, 1);
	mutex_unlock(&hub->lock);
	if (ret)
		dev_warn(dev, "suspend notification failed: %d\n", ret);

	disable_irq(hub->irq);
	/* While the AP sleeps, the MCU reports only what comes near or leaves. */
	if (hub->enabled & BIT(SSP_PROX))
		hub->irq_wake = !enable_irq_wake(hub->irq);
	return 0;
}

static int ssp_resume(struct device *dev)
{
	struct ssp_hub *hub = dev_get_drvdata(dev);
	u8 cmd = SSP_MSG_STATUS_RESUME;
	int ret;

	if (!hub->running)
		return 0;

	if (hub->irq_wake)
		disable_irq_wake(hub->irq);
	hub->irq_wake = false;
	enable_irq(hub->irq);

	mutex_lock(&hub->lock);
	ret = ssp_cmd_ack(hub, &cmd, 1);
	mutex_unlock(&hub->lock);
	if (ret)
		dev_warn(dev, "resume notification failed: %d\n", ret);

	return 0;
}

static DEFINE_SIMPLE_DEV_PM_OPS(ssp_pm_ops, ssp_suspend, ssp_resume);

static const struct of_device_id ssp_of_match[] = {
	{ .compatible = "samsung,jflte-sensorhub" },
	{ }
};
MODULE_DEVICE_TABLE(of, ssp_of_match);

static const struct i2c_device_id ssp_id[] = {
	{ "jflte-sensorhub" },
	{ }
};
MODULE_DEVICE_TABLE(i2c, ssp_id);

static struct i2c_driver ssp_driver = {
	.driver = {
		.name = "samsung-ssp-i2c",
		.of_match_table = ssp_of_match,
		.pm = pm_sleep_ptr(&ssp_pm_ops),
	},
	.probe = ssp_probe,
	.remove = ssp_remove,
	.id_table = ssp_id,
};
module_i2c_driver(ssp_driver);

MODULE_DESCRIPTION("Samsung SSP sensor hub (I2C, Galaxy S4)");
MODULE_LICENSE("GPL");
