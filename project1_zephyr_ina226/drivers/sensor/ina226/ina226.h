/*
 * Copyright (c) 2024 Sumedh Thakre
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_SENSOR_INA226_H_
#define ZEPHYR_DRIVERS_SENSOR_INA226_H_

#include <zephyr/drivers/sensor.h>

/*
 * Extended sensor channels specific to INA226.
 * These are defined in the driver's DTS binding and used via
 * SENSOR_CHAN_PRIV_START offsets when upstream channels are insufficient.
 */
#define INA226_CHAN_SHUNT_VOLTAGE   (SENSOR_CHAN_PRIV_START + 0)

#endif /* ZEPHYR_DRIVERS_SENSOR_INA226_H_ */
