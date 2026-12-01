/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * NXP FS26 safety system basis chip: device-specific API of the "nxp,fs26-sbc" driver.
 *
 * The challenger watchdog is Zephyr's watchdog API on the same device:
 *   - wdt_install_timeout(): window.max is the window period (1..1024 ms, one of the FS26's
 *     periods), window.min the closed part (period x 31.25/37.5/50/62.5/68.75 %). Flags:
 *     WDT_FLAG_RESET_SOC (a bad refresh asserts RSTB and FS0B) or WDT_FLAG_RESET_NONE (FS0B
 *     only). One channel (0); no callback.
 *   - wdt_setup(): back to INIT_FS if needed, the fail-safe configuration (devicetree plus the
 *     window), and INIT_FS closed by a good refresh - within the 256 ms the chip allows.
 *   - wdt_feed(): a challenger refresh. Waits for the open part of the window if called in the
 *     closed part. -EIO if the chip judged it bad (the flags are cleared and counted). The chip
 *     counts +2 per bad refresh (missed window or wrong answer) and -1 per good one, and
 *     reacts (RSTB and/or FS0B, as installed) when the count reaches wd-error-limit: with the
 *     default 6 the third bad refresh in a row, or after a missed refresh about three periods
 *     after the last good one (measured on the MR-CANHUBK3, 256 ms window: 762-766 ms).
 *     While fs26_sbc_get_boot_info() reports BAD_WD_* from before this boot and
 *     fs26_sbc_clear_boot_flags() has not been called, only a bad refresh of a kind not
 *     already flagged is reported: the chip's error counter is not readable.
 *   - wdt_disable(): back through INIT_FS with the window disabled, as before a reset that
 *     hands the chip to a loader running Zephyr's nxp,fs26-wdog driver.
 *
 * Everything else the chip does is below. Nothing here changes the chip before it is called:
 * the first call captures what the chip recorded before this boot (fs26_sbc_get_boot_info()),
 * and nothing but fs26_sbc_clear_boot_flags() clears those records.
 */
#ifndef ZEPHYR_INCLUDE_DRIVERS_WATCHDOG_WDT_NXP_FS26_SBC_H_
#define ZEPHYR_INCLUDE_DRIVERS_WATCHDOG_WDT_NXP_FS26_SBC_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/** FS_STATES[4:0] (DS 22.3). */
enum fs26_sbc_state {
	FS26_SBC_STATE_DEBUG_ENTRY = 0x4,
	FS26_SBC_STATE_ENABLE_MON = 0x6,
	FS26_SBC_STATE_RSTB_RELEASE = 0x8,
	FS26_SBC_STATE_INIT_FS = 0x9,
	FS26_SBC_STATE_SAFETY_OUT_NOT = 0xA,
	FS26_SBC_STATE_NORMAL = 0xB,
};

/** M_WIO_FLG.WUEVENT: what woke the chip (DS 17.16). */
enum fs26_sbc_wake_event {
	FS26_SBC_WAKE_NONE = 0x0, /**< a plain power-on, or the flag was cleared */
	FS26_SBC_WAKE_WAKE1 = 0x1,
	FS26_SBC_WAKE_WAKE2 = 0x2,
	FS26_SBC_WAKE_GPIO1 = 0x3,
	FS26_SBC_WAKE_GPIO2 = 0x4,
	FS26_SBC_WAKE_LDT = 0x5,
	FS26_SBC_WAKE_SPI = 0x6,
	FS26_SBC_WAKE_DFS = 0x8,     /**< recovery from deep fail-safe */
	FS26_SBC_WAKE_BATTERY = 0xF, /**< main state machine reset by supply loss */
};

/** FS_STATES fields (struct fs26_sbc_boot_info.fs_states). */
#define FS26_SBC_FS_STATES_STATE_MASK 0x1FU
#define FS26_SBC_FS_STATES_DBG_MODE   BIT(13)

/** FS_SAFE_IOS_1 bits worth naming to a caller. */
#define FS26_SBC_SAFE_IOS_1_EXT_RSTB   BIT(15) /**< RSTB was driven low externally */
#define FS26_SBC_SAFE_IOS_1_RSTB_EVENT BIT(12) /**< the chip asserted RSTB */
#define FS26_SBC_SAFE_IOS_1_FS0B_SNS   BIT(8)  /**< FS0B released (high) */

/** FS_DIAG_SAFETY1 bits worth naming to a caller. */
#define FS26_SBC_DIAG1_BAD_WD_DATA   BIT(10)
#define FS26_SBC_DIAG1_BAD_WD_TIMING BIT(9)

/** WAKE pins, for fs26_sbc_wake_levels() and struct fs26_sbc_lpoff_cfg. */
#define FS26_SBC_WAKE1 BIT(0)
#define FS26_SBC_WAKE2 BIT(1)

struct fs26_sbc_status {
	uint8_t fs_state; /**< enum fs26_sbc_state */
	bool debug_mode;  /**< DEBUG pin at power-on: watchdog inactive, FS0B cannot be released */
	bool reg_corrupt; /**< an INIT_FS register lost its complement */
	bool fs0b_released;
	uint8_t flt_err_cnt;   /**< fault error counter, FS_I_FSSM[3:0] */
	uint16_t grl_flags;    /**< FS_GRL_FLAGS */
	uint16_t diag_safety1; /**< FS_DIAG_SAFETY1 */
	uint16_t ovuv_status;  /**< FS_OVUV_REG_STATUS */
	uint16_t m_status;     /**< M_STATUS: regulators and WAKE pin levels */
	uint16_t safe_ios1;    /**< FS_SAFE_IOS_1 */
	/* Since boot, by this driver. */
	uint32_t refreshes;
	uint32_t bad_refreshes;
	uint32_t spi_errors;
};

/** What the chip recorded before this boot, as found by the first call into the driver. */
struct fs26_sbc_boot_info {
	uint16_t m_wio_flg;    /**< M_WIO_FLG */
	uint16_t m_memory0;    /**< M_MEMORY0 (survives LPOFF, not a power-on reset) */
	uint16_t m_memory1;    /**< M_MEMORY1 */
	uint16_t safe_ios1;    /**< FS_SAFE_IOS_1: did the chip assert RSTB? */
	uint16_t diag_safety1; /**< FS_DIAG_SAFETY1: bad refreshes before this boot, BIST */
	uint16_t fs_states;    /**< FS_STATES */
	enum fs26_sbc_wake_event wake_event;
	bool bist_ok; /**< ABIST1 passed and LBIST OK */
};

/** Wake sources for fs26_sbc_lpoff(). */
struct fs26_sbc_lpoff_cfg {
	uint8_t wake_pins;  /**< FS26_SBC_WAKE1 | FS26_SBC_WAKE2: pins that wake the chip */
	uint8_t active_low; /**< of those, the ones that wake on a low level */
	uint32_t timer_s;   /**< long duration timer wake-up after this many seconds, 0: none */
};

/** Snapshot of the chip's state, and this driver's counters. */
int fs26_sbc_get_status(const struct device *dev, struct fs26_sbc_status *out);

/** What the chip recorded before this boot. -EIO if the chip never answered. */
int fs26_sbc_get_boot_info(const struct device *dev, struct fs26_sbc_boot_info *out);

/**
 * Clear the records of the boot (wake event, RSTB flags, FS_DIAG_SAFETY1 including bad
 * refreshes, main and OV/UV flags), logged first. The driver clears none of them otherwise: a
 * loader that runs before the application should not call this, so the application can still
 * read why the chip reset the MCU.
 */
int fs26_sbc_clear_boot_flags(const struct device *dev);

/** Leave DEBUG mode: the watchdog becomes active. */
int fs26_sbc_exit_debug(const struct device *dev);

/**
 * Release FS0B (DS 22.11.4), with the word derived from the current token.
 * @retval 0 FS0B released
 * @retval -EBUSY the fault error counter is not 0, or DEBUG mode: the chip would refuse
 * @retval -EIO the chip did not release it
 */
int fs26_sbc_release_fs0b(const struct device *dev);

/** Levels of the WAKE pins now: FS26_SBC_WAKE1/2 set where high. */
int fs26_sbc_wake_levels(const struct device *dev, uint8_t *high);

/** M_MEMORY0/1 (@p idx 0 or 1): two words that survive LPOFF but not a power-on reset. */
int fs26_sbc_memory_write(const struct device *dev, uint8_t idx, uint16_t value);

/**
 * Arm @p cfg's wake sources and request LPOFF (every regulator off, the MCU with them; a
 * wake-up is a power-on reset). Preceded by a good refresh in the open window; the two keys
 * follow within their 10 ms.
 * @return only if the chip did not power down: -EIO, or the SPI error. The watchdog then keeps
 *         running; the next wdt_feed() is due within the window.
 */
int fs26_sbc_lpoff(const struct device *dev, const struct fs26_sbc_lpoff_cfg *cfg);

#ifdef CONFIG_WDT_NXP_FS26_SBC_BENCH
/**
 * Bench only: one refresh with a deliberately wrong answer, in the open window. With
 * WDT_FLAG_RESET_SOC the chip may reset the MCU before this returns.
 * @return 0 if the chip flagged it bad (BAD_WD_DATA), -EIO if it did not, or the SPI error.
 */
int fs26_sbc_bench_bad_answer(const struct device *dev);

/** Bench only: read any register (0x00-0x19, 0x40-0x59) as it is. */
int fs26_sbc_bench_read(const struct device *dev, uint8_t addr, uint16_t *v);
#endif

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_WATCHDOG_WDT_NXP_FS26_SBC_H_ */
