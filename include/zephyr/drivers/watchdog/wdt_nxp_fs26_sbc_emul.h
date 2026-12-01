/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * NXP FS26 safety SBC emulator on Zephyr's SPI emulator bus (native_sim spi0), under the
 * nxp,fs26-sbc driver, for its tests and those of applications using it.
 *
 * What it checks the way the chip does (FS26 data sheet Rev. 3, sections 15, 17, 22):
 *   - 32-bit frames with CRC-8 (0x1D, seed 0xFF over bits 31:8); a bad CRC is ignored and
 *     flagged (FS_DIAG_SAFETY1.SPI_FS_CRC);
 *   - INIT_FS: FS_I_ registers and FS_WDW_DURATION are writable only there; the first good
 *     refresh closes it, and a register whose complement does not match sets REG_CORRUPT;
 *     no closing refresh within 256 ms of entering it asserts RSTB;
 *   - challenger watchdog: the answer must match the current token (DS 22.6.1, computed here
 *     independently of wdt_nxp_fs26_sbc_proto.h), and must fall in the open part of the window
 * (duty cycle from FS_WDW_DURATION); a window that ends without a refresh is a bad refresh; a new
 * token after each good refresh;
 *   - FS0B release (DS 22.11.4): only with the fault error counter at 0, outside DEBUG mode,
 *     with the word derived from the current token;
 *   - GOTO_INIT only after a good refresh; LPOFF only from 0xA5 then 0x5A within 10 ms.
 *
 * Measured on the MR-CANHUBK3's FS26 (2026-12-01, 256 ms window, WD_ERR_LIMIT 6, reaction
 * RSTB + FS0B) and modelled so:
 *   - a bad refresh, missed window or wrong answer, adds 2 to the watchdog error counter and a
 *     good refresh takes 1 off; the reaction comes when it reaches the limit: refreshes
 *     stopped -> MCU reset 762-766 ms after the last good one (the third missed window);
 *     b b -> none, b b b -> reset, b b g b -> none, b b g b b -> reset;
 *   - one bad refresh leaves FS0B released;
 *   - FS_I_WD_CFG reads back without the error counter (bits 3:0 are 0).
 *
 * Modelled more simply than the silicon (assumptions, not measured):
 *   - after INIT_FS closes the state is NORMAL; FS0B is tracked separately (FS0B_SNS);
 *   - the reaction: RSTB_EVENT set, FS0B asserted, fault error counter + 1, watchdog error
 *     counter back to 0. The MCU is not reset: the test sees the event;
 *   - the fault error counter comes down by 1 for a good refresh with the refresh counter at
 *     WD_RFR_LIMIT (as the data sheet describes; on the chip it read 0 within 1.1 s of an RSTB
 *     reaction);
 *   - the LPOFF request is recorded; the emulated chip stays powered (the firmware's
 *     "still powered" path runs).
 */
#ifndef ZEPHYR_INCLUDE_DRIVERS_WATCHDOG_WDT_NXP_FS26_SBC_EMUL_H_
#define ZEPHYR_INCLUDE_DRIVERS_WATCHDOG_WDT_NXP_FS26_SBC_EMUL_H_

#include <stdbool.h>
#include <stdint.h>
#include <zephyr/drivers/emul.h>

/** How z-loader leaves the chip, and what happened before this boot. */
struct fs26_emul_boot {
	bool debug_mode;      /**< DEBUG pin high at power-on: watchdog inactive */
	uint8_t flt_err_cnt;  /**< fault error counter */
	uint16_t m_wio_flg;   /**< M_WIO_FLG (wake event in bits 11:8) */
	uint16_t m_memory0;   /**< M_MEMORY0 */
	uint16_t safe_ios1;   /**< FS_SAFE_IOS_1 flag bits (RSTB_EVENT, EXT_RSTB, ...) */
	uint16_t diag1_flags; /**< FS_DIAG_SAFETY1 W1C flags (BAD_WD_*) */
	uint16_t m_status;    /**< M_STATUS (WAKE pin levels) */
};

/** The chip as seen at the moment of the LPOFF request. */
struct fs26_emul_lpoff {
	bool requested;
	uint16_t m_wio_cfg;
	uint16_t m_ldt_ctrl;
	uint16_t m_ldt_cfg2;
	uint16_t m_ldt_cfg3;
	uint16_t m_memory0;
};

struct fs26_emul_counts {
	uint32_t good_refreshes;
	uint32_t bad_data;            /**< wrong answer */
	uint32_t bad_timing;          /**< answer in the closed window, or no answer in a window */
	uint32_t rstb_events;         /**< RSTB reactions (watchdog limit, INIT_FS timeout) */
	uint32_t init_timeouts;       /**< INIT_FS not closed within 256 ms */
	uint32_t init_writes_refused; /**< FS_I_ / WDW_DURATION written outside INIT_FS */
	uint32_t goto_init_refused;   /**< GOTO_INIT not right after a good refresh */
	uint32_t release_refused;     /**< FS0B release word wrong, or counter not 0, or DEBUG */
	uint32_t crc_errors;          /**< frames from the MCU with a bad CRC */
};

/** Power-on: the state z-loader leaves (window disabled, INIT_FS closed) plus @p boot. */
void fs26_emul_reset(const struct emul *e, const struct fs26_emul_boot *boot);

/** No answer on the bus (MISO stuck: every frame fails its CRC on the MCU side). */
void fs26_emul_set_absent(const struct emul *e, bool absent);

/** The next watchdog answer counts as wrong data, whatever it is. */
void fs26_emul_corrupt_next_answer(const struct emul *e);

/** A fault reaction (as an OV/UV with RSTB/FS0B reaction would): FS0B asserted, counter + 1. */
void fs26_emul_fault(const struct emul *e);

void fs26_emul_set_debug(const struct emul *e, bool debug);
void fs26_emul_set_m_status(const struct emul *e, uint16_t m_status);

uint8_t fs26_emul_state(const struct emul *e);      /**< FS_STATES[4:0] */
uint32_t fs26_emul_window_ms(const struct emul *e); /**< 0: window disabled */
bool fs26_emul_fs0b_released(const struct emul *e);
bool fs26_emul_reg_corrupt(const struct emul *e);
uint8_t fs26_emul_flt_err_cnt(const struct emul *e);
uint16_t fs26_emul_reg(const struct emul *e, uint8_t addr); /**< stored value, as last written */
void fs26_emul_counts(const struct emul *e, struct fs26_emul_counts *out);
void fs26_emul_lpoff(const struct emul *e, struct fs26_emul_lpoff *out);

#endif /* ZEPHYR_INCLUDE_DRIVERS_WATCHDOG_WDT_NXP_FS26_SBC_EMUL_H_ */
