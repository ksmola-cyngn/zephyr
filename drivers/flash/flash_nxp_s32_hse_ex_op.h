/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef ZEPHYR_DRIVERS_FLASH_FLASH_NXP_S32_HSE_EX_OP_H_
#define ZEPHYR_DRIVERS_FLASH_FLASH_NXP_S32_HSE_EX_OP_H_

#include <zephyr/device.h>

int flash_nxp_s32_hse_ex_op(const struct device *dev, uint16_t code, const uintptr_t in,
			    void *out);

#endif /* ZEPHYR_DRIVERS_FLASH_FLASH_NXP_S32_HSE_EX_OP_H_ */
