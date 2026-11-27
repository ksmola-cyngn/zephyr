/*
 * Copyright 2023, 2025 NXP
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#include <zephyr/devicetree.h>
#include <zephyr/linker/devicetree_regions.h>
#include <zephyr/arch/arm/mpu/arm_mpu_mem_cfg.h>
#include <zephyr/toolchain.h>

#if !defined(CONFIG_XIP)
extern char _rom_attr[];
#endif

#define REGION_PERIPHERAL_BASE_ADDRESS 0x40000000
#define REGION_PERIPHERAL_SIZE         REGION_512M

#if defined(CONFIG_XIP) && (CONFIG_FLASH_SIZE > 4096)
BUILD_ASSERT((CONFIG_FLASH_BASE_ADDRESS == 0x400000) && (CONFIG_FLASH_SIZE <= 8192),
	     "Flash region assumes at most 8 MiB of flash at 0x00400000");
#define FLASH_16M_SRD ((0xC2U << MPU_RASR_SRD_Pos) & MPU_RASR_SRD_Msk)
#endif

static struct arm_mpu_region mpu_regions[] = {

	/* ERR011573: use first region to prevent speculative access in entire memory space */
	MPU_REGION_ENTRY("UNMAPPED", 0, {REGION_4G | MPU_RASR_XN_Msk | P_NA_U_NA_Msk}),

	/* Keep before CODE region so it can be overlapped by SRAM CODE in non-XIP systems */
	MPU_REGION_ENTRY("SRAM", DT_CHOSEN_SRAM_ADDR, REGION_RAM_ATTR(REGION_SRAM_SIZE)),

#if defined(CONFIG_XIP) && (CONFIG_FLASH_SIZE > 4096)
	/*
	 * Flash 0x00400000-0x00BFFFFF: 16 MiB region at 0, subregions 1, 6, 7 disabled.
	 * Subregion 0 covers the ITCM.
	 */
	MPU_REGION_ENTRY("FLASH", 0, REGION_FLASH_ATTR(REGION_16M | FLASH_16M_SRD)),
#elif defined(CONFIG_XIP)
	MPU_REGION_ENTRY("FLASH", CONFIG_FLASH_BASE_ADDRESS, REGION_FLASH_ATTR(REGION_FLASH_SIZE)),
#else
	/* Run from SRAM */
	MPU_REGION_ENTRY("CODE", DT_CHOSEN_SRAM_ADDR, {(uint32_t)_rom_attr}),
#endif

	MPU_REGION_ENTRY("PERIPHERALS", REGION_PERIPHERAL_BASE_ADDRESS,
			 REGION_IO_ATTR(REGION_PERIPHERAL_SIZE)),

#if DT_HAS_COMPAT_STATUS_OKAY(nxp_otp_uid)
	/* Chip UID in UTEST, read-only, privileged */
	MPU_REGION_ENTRY("UID", 0x1B000040,
			 {DEVICE_NON_SHAREABLE | NOT_EXEC | REGION_32B | P_RO_U_NA_Msk}),
#endif

	/* No PPB region: the MPU doesn't apply to it */
};

const struct arm_mpu_config mpu_config = {
	.num_regions = ARRAY_SIZE(mpu_regions),
	.mpu_regions = mpu_regions,
};
