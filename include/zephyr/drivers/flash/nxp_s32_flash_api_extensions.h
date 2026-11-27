/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief NXP S32 extended flash operations: debug lock through the HSE firmware
 *
 * The S32K3 has no flash read protection as such. Leaving the CUST_DEL lifecycle closes the
 * debug port; a debugger opens it again with the debug key (password). Lifecycle changes and
 * the debug key are one-time programmable.
 *
 * Privileged callers only: from user mode these return -EACCES.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_FLASH_NXP_S32_FLASH_API_EXTENSIONS_H_
#define ZEPHYR_INCLUDE_DRIVERS_FLASH_NXP_S32_FLASH_API_EXTENSIONS_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/drivers/flash.h>

#ifdef __cplusplus
extern "C" {
#endif

enum flash_nxp_s32_ex_ops {
	/**
	 * Read the protection state.
	 *
	 * @p in unused. @p out: struct flash_nxp_s32_protection.
	 */
	FLASH_NXP_S32_EX_OP_PROTECTION_GET = FLASH_EX_OP_VENDOR_BASE,
	/**
	 * Write the debug key. One-time programmable, CUST_DEL only.
	 *
	 * @p in: const struct flash_nxp_s32_debug_key *. @p out unused.
	 * Needs CONFIG_FLASH_NXP_S32_HSE_PROTECTION_PERMANENT.
	 */
	FLASH_NXP_S32_EX_OP_SET_DEBUG_KEY,
	/**
	 * Format the HSE key catalogs. Needed once before the lifecycle can advance.
	 * Formatting again erases all HSE keys.
	 *
	 * @p in: const struct flash_nxp_s32_key_catalogs *, or 0 for the default catalogs.
	 * @p out unused.
	 */
	FLASH_NXP_S32_EX_OP_FORMAT_KEY_CATALOGS,
	/**
	 * Advance the lifecycle. Closes the debug port.
	 *
	 * @p in: target lifecycle, FLASH_NXP_S32_LC_*. @p out unused.
	 * The simulated lifecycles revert at the next reset. The others are permanent and need
	 * CONFIG_FLASH_NXP_S32_HSE_PROTECTION_PERMANENT.
	 */
	FLASH_NXP_S32_EX_OP_ADVANCE_LIFECYCLE,
};

/** @name Lifecycles
 * @{
 */
#define FLASH_NXP_S32_LC_CUST_DEL           0x04U
#define FLASH_NXP_S32_LC_OEM_PROD           0x08U
#define FLASH_NXP_S32_LC_IN_FIELD           0x10U
#define FLASH_NXP_S32_LC_PRE_FA             0x14U
#define FLASH_NXP_S32_LC_SIMULATED_OEM_PROD 0xA6U
#define FLASH_NXP_S32_LC_SIMULATED_IN_FIELD 0xA7U
/** @} */

/** Debug key length, in bytes */
#define FLASH_NXP_S32_DEBUG_KEY_LEN 16U

/** Debug authorization modes */
enum flash_nxp_s32_debug_auth {
	FLASH_NXP_S32_DEBUG_AUTH_PASSWORD = 0,
	FLASH_NXP_S32_DEBUG_AUTH_CHALLENGE_RESPONSE = 1,
};

/** Output of FLASH_NXP_S32_EX_OP_PROTECTION_GET */
struct flash_nxp_s32_protection {
	/** Current lifecycle, FLASH_NXP_S32_LC_* (a simulated one reads as the real one) */
	uint8_t lifecycle;
	/** Debug authorization mode, enum flash_nxp_s32_debug_auth */
	uint8_t debug_auth;
	/** The debug key has been written */
	bool debug_key_set;
	/** The HSE key catalogs have been formatted */
	bool key_catalogs_formatted;
	/** First 16 bytes of SHA-224 of the debug key, if set */
	uint8_t debug_key_hash[16];
};

/** Input of FLASH_NXP_S32_EX_OP_SET_DEBUG_KEY */
struct flash_nxp_s32_debug_key {
	uint8_t key[FLASH_NXP_S32_DEBUG_KEY_LEN];
};

/**
 * One key group of an HSE key catalog, as the HSE firmware expects it. A catalog is an
 * array of these ending with an all-zero entry.
 */
struct flash_nxp_s32_key_group {
	uint8_t mu_mask;
	uint8_t owner;
	uint8_t key_type;
	uint8_t num_slots;
	uint16_t max_key_bits;
	uint8_t reserved[2];
};

/** Input of FLASH_NXP_S32_EX_OP_FORMAT_KEY_CATALOGS */
struct flash_nxp_s32_key_catalogs {
	const struct flash_nxp_s32_key_group *nvm;
	const struct flash_nxp_s32_key_group *ram;
};

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_FLASH_NXP_S32_FLASH_API_EXTENSIONS_H_ */
