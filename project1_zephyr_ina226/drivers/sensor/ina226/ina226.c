/*
 * Copyright (c) 2024 Sumedh Thakre <tsunedh74@gmail.com>
 * GitHub: https://github.com/tsunedh74-droid
 * SPDX-License-Identifier: Apache-2.0
 *
 * INA226 Bidirectional Current/Power Monitor Driver
 * Ported to Zephyr RTOS sensor subsystem
 *
 * Datasheet: Texas Instruments SBOS547A
 * I2C Address: 0x40 - 0x4F (configurable via A0/A1 pins)
 */

#define DT_DRV_COMPAT ti_ina226

#include <zephyr/kernel.h>
#include <zephyr/device.h>
#include <zephyr/drivers/sensor.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/__assert.h>

#include "ina226.h"

LOG_MODULE_REGISTER(INA226, CONFIG_SENSOR_LOG_LEVEL);

/* -----------------------------------------------------------------------
 * Register Map
 * --------------------------------------------------------------------- */
#define INA226_REG_CONFIGURATION    0x00
#define INA226_REG_SHUNT_VOLTAGE    0x01
#define INA226_REG_BUS_VOLTAGE      0x02
#define INA226_REG_POWER            0x03
#define INA226_REG_CURRENT          0x04
#define INA226_REG_CALIBRATION      0x05
#define INA226_REG_MASK_ENABLE      0x06
#define INA226_REG_ALERT_LIMIT      0x07
#define INA226_REG_DIE_ID           0xFF

/* Configuration register bit fields */
#define INA226_CFG_RESET            BIT(15)
#define INA226_CFG_AVG_SHIFT        9
#define INA226_CFG_AVG_MASK         (0x7 << INA226_CFG_AVG_SHIFT)
#define INA226_CFG_VBUSCT_SHIFT     6
#define INA226_CFG_VBUSCT_MASK      (0x7 << INA226_CFG_VBUSCT_SHIFT)
#define INA226_CFG_VSHCT_SHIFT      3
#define INA226_CFG_VSHCT_MASK       (0x7 << INA226_CFG_VSHCT_SHIFT)
#define INA226_CFG_MODE_MASK        0x7

/* Die ID — used to verify correct device on bus */
#define INA226_DIE_ID_VALUE         0x2260
#define INA226_DIE_ID_MASK          0xFFF0

/* Fixed LSB values per datasheet */
#define INA226_SHUNT_VOLTAGE_LSB_UV 2500   /* 2.5 µV */
#define INA226_BUS_VOLTAGE_LSB_UV   1250   /* 1.25 mV expressed as 1250 µV */

/* Calibration formula: CAL = 0.00512 / (Current_LSB * Rshunt_ohms)
 * With Current_LSB in A and Rshunt in Ω.
 * We store Rshunt in micro-ohms and Current_LSB in nA to keep integer math. */
#define INA226_CAL_SCALE            5120000ULL

/* -----------------------------------------------------------------------
 * Driver private data
 * --------------------------------------------------------------------- */
struct ina226_data {
	int16_t  shunt_voltage_raw;   /* signed, 2.5 µV/LSB          */
	uint16_t bus_voltage_raw;     /* unsigned, 1.25 mV/LSB        */
	int16_t  current_raw;         /* signed, Current_LSB/LSB      */
	uint16_t power_raw;           /* unsigned, 25 * Current_LSB   */
	uint16_t calibration;         /* computed CAL register value   */
	uint32_t current_lsb_ua;      /* current LSB in µA            */
};

struct ina226_config {
	struct i2c_dt_spec bus;
	uint16_t           config_reg;     /* pre-built CFG register value */
	uint32_t           rshunt_uohm;    /* shunt resistance in µΩ       */
	uint32_t           max_current_ma; /* maximum expected current (mA) */
	bool               alert_enabled;
};

/* -----------------------------------------------------------------------
 * Low-level I2C helpers
 * --------------------------------------------------------------------- */
static int ina226_reg_read(const struct device *dev, uint8_t reg, uint16_t *val)
{
	const struct ina226_config *cfg = dev->config;
	uint8_t buf[2];
	int ret;

	ret = i2c_write_read_dt(&cfg->bus, &reg, sizeof(reg), buf, sizeof(buf));
	if (ret < 0) {
		LOG_ERR("Failed to read register 0x%02X: %d", reg, ret);
		return ret;
	}

	*val = sys_get_be16(buf);
	return 0;
}

static int ina226_reg_write(const struct device *dev, uint8_t reg, uint16_t val)
{
	const struct ina226_config *cfg = dev->config;
	uint8_t buf[3] = { reg, val >> 8, val & 0xFF };
	int ret;

	ret = i2c_write_dt(&cfg->bus, buf, sizeof(buf));
	if (ret < 0) {
		LOG_ERR("Failed to write register 0x%02X: %d", reg, ret);
	}
	return ret;
}

/* -----------------------------------------------------------------------
 * Calibration
 * --------------------------------------------------------------------- */
static int ina226_compute_calibration(const struct device *dev)
{
	const struct ina226_config *cfg = dev->config;
	struct ina226_data *data = dev->data;

	/*
	 * Current_LSB (µA) = max_current (µA) / 2^15
	 * CAL = 5120000 / (Current_LSB_µA * Rshunt_µΩ / 1e6)
	 *     = 5120000 * 1e6 / (Current_LSB_µA * Rshunt_µΩ)
	 *
	 * Using 64-bit arithmetic to avoid overflow.
	 */
	uint32_t max_current_ua = cfg->max_current_ma * 1000U;
	data->current_lsb_ua = (max_current_ua + 32767U) / 32768U; /* ceil */

	uint64_t cal = INA226_CAL_SCALE * 1000000ULL;
	cal /= ((uint64_t)data->current_lsb_ua * cfg->rshunt_uohm);

	if (cal > UINT16_MAX) {
		LOG_ERR("Calibration value overflow: %llu", cal);
		return -ERANGE;
	}

	data->calibration = (uint16_t)cal;
	LOG_DBG("CAL=0x%04X, Current_LSB=%uµA", data->calibration,
		data->current_lsb_ua);
	return 0;
}

/* -----------------------------------------------------------------------
 * Sensor API: sample_fetch
 * --------------------------------------------------------------------- */
static int ina226_sample_fetch(const struct device *dev,
			       enum sensor_channel chan)
{
	struct ina226_data *data = dev->data;
	uint16_t raw;
	int ret;

	/* Always read both shunt and bus voltage for coherent snapshot */
	if (chan == SENSOR_CHAN_ALL || chan == SENSOR_CHAN_VOLTAGE) {
		ret = ina226_reg_read(dev, INA226_REG_BUS_VOLTAGE, &raw);
		if (ret < 0) {
			return ret;
		}
		data->bus_voltage_raw = raw;
	}

	if (chan == SENSOR_CHAN_ALL || chan == SENSOR_CHAN_CURRENT) {
		ret = ina226_reg_read(dev, INA226_REG_SHUNT_VOLTAGE, &raw);
		if (ret < 0) {
			return ret;
		}
		data->shunt_voltage_raw = (int16_t)raw;

		ret = ina226_reg_read(dev, INA226_REG_CURRENT, &raw);
		if (ret < 0) {
			return ret;
		}
		data->current_raw = (int16_t)raw;
	}

	if (chan == SENSOR_CHAN_ALL || chan == SENSOR_CHAN_POWER) {
		ret = ina226_reg_read(dev, INA226_REG_POWER, &raw);
		if (ret < 0) {
			return ret;
		}
		data->power_raw = raw;
	}

	return 0;
}

/* -----------------------------------------------------------------------
 * Sensor API: channel_get
 * --------------------------------------------------------------------- */
static int ina226_channel_get(const struct device *dev,
			      enum sensor_channel chan,
			      struct sensor_value *val)
{
	const struct ina226_data *data = dev->data;
	int64_t tmp;

	switch (chan) {
	case SENSOR_CHAN_VOLTAGE:
		/*
		 * Bus voltage: LSB = 1.25 mV = 1250 µV
		 * sensor_value: val1 = V, val2 = µV remainder
		 */
		tmp = (int64_t)data->bus_voltage_raw * INA226_BUS_VOLTAGE_LSB_UV;
		val->val1 = (int32_t)(tmp / 1000000);
		val->val2 = (int32_t)(tmp % 1000000);
		break;

	case SENSOR_CHAN_CURRENT:
		/*
		 * Current: LSB = current_lsb_ua µA
		 * sensor_value in Amperes: val1 = A, val2 = µA remainder
		 */
		tmp = (int64_t)data->current_raw * data->current_lsb_ua;
		val->val1 = (int32_t)(tmp / 1000000);
		val->val2 = (int32_t)(tmp % 1000000);
		break;

	case SENSOR_CHAN_POWER:
		/*
		 * Power LSB = 25 * Current_LSB_µA  (in µW)
		 * Convert to Watts for sensor_value
		 */
		tmp = (int64_t)data->power_raw * 25LL * data->current_lsb_ua;
		val->val1 = (int32_t)(tmp / 1000000);
		val->val2 = (int32_t)(tmp % 1000000);
		break;

	default:
		return -ENOTSUP;
	}

	return 0;
}

/* -----------------------------------------------------------------------
 * Sensor API: attr_set  (runtime configuration)
 * --------------------------------------------------------------------- */
static int ina226_attr_set(const struct device *dev,
			   enum sensor_channel chan,
			   enum sensor_attribute attr,
			   const struct sensor_value *val)
{
	ARG_UNUSED(chan);

	if (attr == SENSOR_ATTR_SAMPLING_FREQUENCY) {
		/*
		 * Map Zephyr frequency to INA226 conversion time.
		 * Supported conversion times: 140µs, 204µs, 332µs, 588µs,
		 *   1.1ms, 2.116ms, 4.156ms, 8.244ms
		 * We approximate by setting VBUSCT = VSHCT symmetrically.
		 */
		uint16_t ct_code;
		uint32_t hz = val->val1;

		if      (hz >= 500) ct_code = 0; /* 140 µs */
		else if (hz >= 200) ct_code = 1; /* 204 µs */
		else if (hz >= 100) ct_code = 2; /* 332 µs */
		else if (hz >= 50)  ct_code = 3; /* 588 µs */
		else if (hz >= 10)  ct_code = 4; /* 1.1 ms */
		else if (hz >= 5)   ct_code = 5; /* 2.116 ms */
		else if (hz >= 2)   ct_code = 6; /* 4.156 ms */
		else                ct_code = 7; /* 8.244 ms */

		uint16_t reg;
		int ret = ina226_reg_read(dev, INA226_REG_CONFIGURATION, &reg);
		if (ret < 0) return ret;

		reg &= ~(INA226_CFG_VBUSCT_MASK | INA226_CFG_VSHCT_MASK);
		reg |= (ct_code << INA226_CFG_VBUSCT_SHIFT) |
		       (ct_code << INA226_CFG_VSHCT_SHIFT);
		return ina226_reg_write(dev, INA226_REG_CONFIGURATION, reg);
	}

	return -ENOTSUP;
}

/* -----------------------------------------------------------------------
 * Initialization
 * --------------------------------------------------------------------- */
static int ina226_init(const struct device *dev)
{
	const struct ina226_config *cfg = dev->config;
	uint16_t die_id;
	int ret;

	if (!i2c_is_ready_dt(&cfg->bus)) {
		LOG_ERR("I2C bus %s not ready", cfg->bus.bus->name);
		return -ENODEV;
	}

	/* Soft reset */
	ret = ina226_reg_write(dev, INA226_REG_CONFIGURATION, INA226_CFG_RESET);
	if (ret < 0) {
		return ret;
	}
	k_busy_wait(100); /* datasheet: 100 µs reset time */

	/* Verify die ID */
	ret = ina226_reg_read(dev, INA226_REG_DIE_ID, &die_id);
	if (ret < 0) {
		return ret;
	}
	if ((die_id & INA226_DIE_ID_MASK) != INA226_DIE_ID_VALUE) {
		LOG_ERR("Unexpected die ID: 0x%04X", die_id);
		return -ENODEV;
	}

	/* Compute and write calibration register */
	ret = ina226_compute_calibration(dev);
	if (ret < 0) {
		return ret;
	}
	ret = ina226_reg_write(dev, INA226_REG_CALIBRATION,
			       ((struct ina226_data *)dev->data)->calibration);
	if (ret < 0) {
		return ret;
	}

	/* Write configuration */
	ret = ina226_reg_write(dev, INA226_REG_CONFIGURATION, cfg->config_reg);
	if (ret < 0) {
		return ret;
	}

	LOG_INF("INA226 @ 0x%02X initialized (rshunt=%uµΩ, max_I=%umA)",
		cfg->bus.addr, cfg->rshunt_uohm, cfg->max_current_ma);
	return 0;
}

/* -----------------------------------------------------------------------
 * Driver API vtable
 * --------------------------------------------------------------------- */
static const struct sensor_driver_api ina226_driver_api = {
	.sample_fetch = ina226_sample_fetch,
	.channel_get  = ina226_channel_get,
	.attr_set     = ina226_attr_set,
};

/* -----------------------------------------------------------------------
 * Device tree instantiation macro
 * --------------------------------------------------------------------- */
#define INA226_INIT(n)								\
	static struct ina226_data ina226_data_##n;				\
										\
	static const struct ina226_config ina226_config_##n = {			\
		.bus = I2C_DT_SPEC_INST_GET(n),					\
		.config_reg = (						\
			(DT_INST_PROP(n, avg_samples) << INA226_CFG_AVG_SHIFT) |\
			(DT_INST_PROP(n, vbus_conv_time) << INA226_CFG_VBUSCT_SHIFT) |\
			(DT_INST_PROP(n, vsh_conv_time) << INA226_CFG_VSHCT_SHIFT) |\
			DT_INST_PROP(n, operating_mode)				\
		),								\
		.rshunt_uohm    = DT_INST_PROP(n, rshunt_micro_ohms),		\
		.max_current_ma = DT_INST_PROP(n, max_current_ma),		\
	};									\
										\
	SENSOR_DEVICE_DT_INST_DEFINE(n,						\
		ina226_init,							\
		NULL,								\
		&ina226_data_##n,						\
		&ina226_config_##n,						\
		POST_KERNEL,							\
		CONFIG_SENSOR_INIT_PRIORITY,					\
		&ina226_driver_api);

DT_INST_FOREACH_STATUS_OKAY(INA226_INIT)
