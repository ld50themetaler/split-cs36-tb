/*
 * Copyright 2024 Google LLC
 * Modifications Copyright 2025 sekigon-gonnoc
 * Original source code: https://github.com/zephyrproject-rtos/zephyr/blob/19c6240b6865bcb28e1d786d4dcadfb3a02067a0/include/zephyr/input/input_paw32xx.h
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_INCLUDE_INPUT_PAW32XX_H_
#define ZEPHYR_INCLUDE_INPUT_PAW32XX_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>

/**
 * @brief Set resolution on a paw32xx device
 *
 * @param dev paw32xx device.
 * @param res_cpi CPI resolution, 608 to 4826.
 */
int paw32xx_set_resolution(const struct device *dev, uint16_t res_cpi);

/**
 * @brief Set force awake mode on a paw32xx device
 *
 * @param dev paw32xx device.
 * @param enable whether to enable or disable force awake mode.
 */
int paw32xx_force_awake(const struct device *dev, bool enable);

/**
 * @brief Set sleep mode on a paw32xx device
 *
 * @param dev paw32xx device.
 * @param mode 0 = normal (Sleep1+Sleep2), 1 = Sleep1 only (fast wake), 2 = force awake.
 */
int paw32xx_set_sleep_mode(const struct device *dev, uint8_t mode);

/**
 * @brief Set active motion polling interval in milliseconds
 *
 * @param dev paw32xx device (unused; interval is global).
 * @param poll_ms polling interval in ms (clamped to 4..30).
 */
int paw32xx_set_poll_interval_ms(const struct device *dev, uint16_t poll_ms);

/**
 * @brief Get active motion polling interval in milliseconds
 */
uint16_t paw32xx_get_active_poll_interval_ms(void);

/**
 * @brief Get active applied resolution in CPI (rounded to nearest 38 CPI hardware step)
 */
uint16_t paw32xx_get_active_cpi(void);

#endif /* ZEPHYR_INCLUDE_INPUT_PAW32XX_H_ */
