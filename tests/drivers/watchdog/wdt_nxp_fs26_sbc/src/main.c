/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The nxp,fs26-sbc driver through the watchdog API and wdt_nxp_fs26_sbc.h, against its
 * emulator (wdt_nxp_fs26_sbc_emul.c).
 *
 * One device for the whole program, whose first call captures the boot records: the tests run
 * in order (the numbers).
 */

#include <zephyr/drivers/watchdog/wdt_nxp_fs26_sbc.h>
#include <zephyr/device.h>
#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include <zephyr/drivers/watchdog/wdt_nxp_fs26_sbc_emul.h>
#include "wdt_nxp_fs26.h"

#define NODE           DT_NODELABEL(fs26_wdt)
#define M_STATUS_WK2_S BIT(11)

/* With keep-fail-safe-config the fs26_keep suite (keep.c) runs instead. */
#if !DT_PROP(NODE, keep_fail_safe_config)

static const struct device *const dev = DEVICE_DT_GET(NODE);
static const struct emul *fs26 = EMUL_DT_GET(NODE);

static struct fs26_emul_counts counts(void)
{
	struct fs26_emul_counts c;

	fs26_emul_counts(fs26, &c);
	return c;
}

static struct wdt_timeout_cfg window(uint32_t min, uint32_t max, uint8_t flags)
{
	return (struct wdt_timeout_cfg){.window = {.min = min, .max = max}, .flags = flags};
}

ZTEST(fs26_driver, test_00_boot_records_from_the_first_answer)
{
	const struct fs26_emul_boot boot = {
		.m_wio_flg = FS26_SBC_WAKE_WAKE2 << 8,
		.m_memory0 = 0x1234,
		.safe_ios1 = FS26_SBC_SAFE_IOS_1_RSTB_EVENT,
		/* A badly timed refresh flagged before this boot */
		.diag1_flags = FS26_SBC_DIAG1_BAD_WD_TIMING,
	};
	struct fs26_sbc_boot_info b;

	zassert_true(device_is_ready(dev), "ready without touching the chip");

	fs26_emul_set_absent(fs26, true);
	zassert_equal(fs26_sbc_get_boot_info(dev, &b), -EIO);
	fs26_emul_set_absent(fs26, false);

	fs26_emul_reset(fs26, &boot);
	zassert_ok(fs26_sbc_get_boot_info(dev, &b));
	zassert_equal(b.wake_event, FS26_SBC_WAKE_WAKE2);
	zassert_equal(b.m_memory0, 0x1234);
	zassert_true((b.safe_ios1 & FS26_SBC_SAFE_IOS_1_RSTB_EVENT) != 0U);
	zassert_true((b.diag_safety1 & FS26_SBC_DIAG1_BAD_WD_TIMING) != 0U);
	zassert_true(b.bist_ok);
	zassert_equal(b.fs_states & FS26_SBC_FS_STATES_STATE_MASK, FS26_SBC_STATE_NORMAL);
}

ZTEST(fs26_driver, test_01_install_timeout_takes_only_what_the_chip_has)
{
	struct wdt_timeout_cfg c;

	zassert_equal(wdt_setup(dev, 0), -EINVAL, "setup before a window");

	c = window(128, 256, WDT_FLAG_RESET_SOC);
	c.callback = (wdt_callback_t)1;
	zassert_equal(wdt_install_timeout(dev, &c), -ENOTSUP, "no callback");
	c = window(150, 300, WDT_FLAG_RESET_SOC);
	zassert_equal(wdt_install_timeout(dev, &c), -EINVAL, "300 ms is not a period");
	c = window(100, 256, WDT_FLAG_RESET_SOC);
	zassert_equal(wdt_install_timeout(dev, &c), -EINVAL, "100/256 is not a duty cycle");
	c = window(128, 256, WDT_FLAG_RESET_CPU_CORE);
	zassert_equal(wdt_install_timeout(dev, &c), -ENOTSUP,
		      "the chip resets the whole MCU or nothing");

	c = window(128, 256, WDT_FLAG_RESET_SOC);
	zassert_ok(wdt_install_timeout(dev, &c));
	zassert_equal(wdt_install_timeout(dev, &c), -ENOMEM, "one channel");
	zassert_equal(wdt_setup(dev, WDT_OPT_PAUSE_HALTED_BY_DBG), -ENOTSUP);
}

ZTEST(fs26_driver, test_02_setup_configures_and_closes_init_fs)
{
	zassert_ok(wdt_setup(dev, 0));

	zassert_equal(fs26_emul_state(fs26), FS_STATES_NORMAL);
	zassert_equal(fs26_emul_window_ms(fs26), 256);
	zassert_false(fs26_emul_reg_corrupt(fs26));
	zassert_equal(fs26_emul_reg(fs26, FS26_FS_I_WD_CFG),
		      WD_ERR_LIMIT_6 | WD_RFR_LIMIT_6 | WD_FS_REACTION_RSTB_FS0B,
		      "devicetree limits, SOC reset");
	zassert_equal(fs26_emul_reg(fs26, FS26_FS_I_FSSM),
		      FLT_ERR_CNT_LIMIT_6 | FLT_ERR_REACTION_RSTB_FS0B | CLK_MON_DIS | DIS8S);
	/* The same words as literals, so a field misplaced in the shared header (the emulator uses
	 * it too) shows: FS_I_WD_CFG 0x4200 is the chip's reset value; FS_I_FSSM has the fault
	 * limit 6 at [15:14], the RSTB and FS0B reaction at [12:11] (reset value 0x50C1),
	 * CLK_MON_DIS bit 5 and DIS8S bit 4.
	 */
	zassert_equal(fs26_emul_reg(fs26, FS26_FS_I_WD_CFG), 0x4200);
	zassert_equal(fs26_emul_reg(fs26, FS26_FS_I_FSSM), 0x5030);
	zassert_equal(counts().init_timeouts, 0);
	zassert_equal(counts().init_writes_refused, 0);
	zassert_equal(counts().goto_init_refused, 0);

	/* The refreshes of setup were good, and the boot's record is still on the chip for
	 * whoever runs next (an application behind a loader using this driver).
	 */
	struct fs26_sbc_status s;

	zassert_ok(fs26_sbc_get_status(dev, &s));
	zassert_equal(s.bad_refreshes, 0, "a flag from before this boot taken for a bad refresh");
	zassert_equal(s.diag_safety1 & (FS26_SBC_DIAG1_BAD_WD_DATA | FS26_SBC_DIAG1_BAD_WD_TIMING),
		      FS26_SBC_DIAG1_BAD_WD_TIMING, "the boot's record was erased");
}

ZTEST(fs26_driver, test_03_feed_too_early_waits_for_the_open_window)
{
	/* Straight after setup's closing refresh: in the closed half. */
	int64_t t0 = k_uptime_get();

	zassert_ok(wdt_feed(dev, 0));
	zassert_true(k_uptime_get() - t0 >= 128 - 16, "returned after %lld ms",
		     k_uptime_get() - t0);
	zassert_equal(counts().bad_timing, 0);
	zassert_equal(wdt_feed(dev, 1), -EINVAL, "one channel");
}

ZTEST(fs26_driver, test_03a_bad_refresh_seen_despite_the_boot_record)
{
	struct fs26_sbc_boot_info b;
	struct fs26_sbc_status s;

	/* A wrong answer sets BAD_WD_DATA, which the boot's record (BAD_WD_TIMING) does not have.
	 * (One of the kind already flagged could not be told apart: the chip does not show its
	 * error counter.)
	 */
	k_msleep(200);
	fs26_emul_corrupt_next_answer(fs26);
	zassert_equal(wdt_feed(dev, 0), -EIO);
	zassert_ok(fs26_sbc_get_status(dev, &s));
	zassert_equal(s.bad_refreshes, 1);

	/* Only clear_boot_flags() clears the record, and what was captured stays. */
	zassert_ok(fs26_sbc_clear_boot_flags(dev));
	zassert_ok(fs26_sbc_get_status(dev, &s));
	zassert_equal(s.diag_safety1 & (FS26_SBC_DIAG1_BAD_WD_DATA | FS26_SBC_DIAG1_BAD_WD_TIMING),
		      0);
	zassert_equal(fs26_emul_reg(fs26, FS26_M_WIO_FLG) & 0x0F00U, 0);
	zassert_ok(fs26_sbc_get_boot_info(dev, &b));
	zassert_equal(b.wake_event, FS26_SBC_WAKE_WAKE2);
	zassert_true((b.diag_safety1 & FS26_SBC_DIAG1_BAD_WD_TIMING) != 0U);

	/* Now flags again tell: a good refresh is good. */
	k_msleep(200);
	zassert_ok(wdt_feed(dev, 0));
}

ZTEST(fs26_driver, test_04_feeding_in_rhythm_for_3_s)
{
	struct fs26_emul_counts before = counts();

	for (int i = 0; i < 15; i++) {
		k_msleep(200);
		zassert_ok(wdt_feed(dev, 0));
	}
	zassert_equal(counts().good_refreshes - before.good_refreshes, 15);
	zassert_equal(counts().bad_timing, before.bad_timing);
	zassert_equal(counts().bad_data, before.bad_data);
}

ZTEST(fs26_driver, test_05_bad_refresh_reported_and_counted)
{
	struct fs26_sbc_status s;

	k_msleep(200);
	fs26_emul_corrupt_next_answer(fs26);
	zassert_equal(wdt_feed(dev, 0), -EIO);
	zassert_ok(fs26_sbc_get_status(dev, &s));
	zassert_equal(s.bad_refreshes, 2, "the one of test_03a, and this");
	zassert_equal(s.diag_safety1 & (FS26_SBC_DIAG1_BAD_WD_DATA | FS26_SBC_DIAG1_BAD_WD_TIMING),
		      0, "cleared");
	k_msleep(200);
	zassert_ok(wdt_feed(dev, 0));
}

ZTEST(fs26_driver, test_06_fs0b_release_only_when_the_chip_allows)
{
	struct fs26_emul_counts before;

	zassert_ok(fs26_sbc_release_fs0b(dev));
	zassert_true(fs26_emul_fs0b_released(fs26));

	fs26_emul_fault(fs26); /* counter 1, FS0B asserted */
	before = counts();
	zassert_equal(fs26_sbc_release_fs0b(dev), -EBUSY);
	zassert_equal(counts().release_refused, before.release_refused, "not even tried");

	fs26_emul_set_debug(fs26, true);
	zassert_equal(fs26_sbc_release_fs0b(dev), -EBUSY);
	fs26_emul_set_debug(fs26, false);
}

ZTEST(fs26_driver, test_07_wake_levels_and_memory)
{
	uint8_t high;

	fs26_emul_set_m_status(fs26, M_STATUS_WK2_S);
	zassert_ok(fs26_sbc_wake_levels(dev, &high));
	zassert_equal(high, FS26_SBC_WAKE2);

	zassert_ok(fs26_sbc_memory_write(dev, 1, 0xBEEF));
	zassert_equal(fs26_emul_reg(fs26, FS26_M_MEMORY1), 0xBEEF);
	zassert_equal(fs26_sbc_memory_write(dev, 2, 0), -EINVAL);
}

ZTEST(fs26_driver, test_08_lpoff)
{
	const struct fs26_sbc_lpoff_cfg bad = {.timer_s = 0x1000000};
	const struct fs26_sbc_lpoff_cfg c = {
		.wake_pins = FS26_SBC_WAKE2, .active_low = FS26_SBC_WAKE2, .timer_s = 60};
	struct fs26_emul_lpoff lp;
	struct fs26_emul_counts before = counts();

	zassert_equal(fs26_sbc_lpoff(dev, &bad), -EINVAL, "the timer has 24 bits");

	zassert_equal(fs26_sbc_lpoff(dev, &c), -EIO, "the emulated chip stays powered");
	fs26_emul_lpoff(fs26, &lp);
	zassert_true(lp.requested);
	zassert_equal(lp.m_wio_cfg, BIT(1) | BIT(9) | BIT(4), "WAKE2 enabled, low level, timer");
	zassert_equal(lp.m_ldt_cfg2, 60);
	zassert_equal(lp.m_ldt_cfg3, 0);

	/* Still powered: the window that LPOFF's refresh opened is fed in time. */
	k_msleep(50);
	zassert_ok(wdt_feed(dev, 0));
	zassert_equal(counts().bad_timing, before.bad_timing);
}

/* Run b (wrong answer) / g (good refresh) back to back; then drain the error counter. */
static uint32_t reactions(const char *seq)
{
	uint32_t before = counts().rstb_events;

	for (const char *c = seq; *c != '\0'; c++) {
		(void)((*c == 'b') ? fs26_sbc_bench_bad_answer(dev) : wdt_feed(dev, 0));
	}
	for (int i = 0; i < 8; i++) {
		zassert_ok(wdt_feed(dev, 0));
	}
	return counts().rstb_events - before;
}

ZTEST(fs26_driver, test_08a_emulator_reacts_as_the_chip_did)
{
	/* The sequences measured on the MR-CANHUBK3 (fs26_emul.h): +2 per bad, -1 per good, the
	 * reaction at 6. Pins the emulator, which every other FS26 test relies on, to the chip.
	 */
	zassert_equal(reactions("b"), 0);
	zassert_equal(reactions("bb"), 0);
	zassert_equal(reactions("bbb"), 1);
	zassert_equal(reactions("bbgb"), 0);
	zassert_equal(reactions("bbgbb"), 1);
}

ZTEST(fs26_driver, test_09_disable_and_set_up_again)
{
	struct wdt_timeout_cfg c = window(32, 64, WDT_FLAG_RESET_NONE);
	struct fs26_emul_counts before = counts();

	/* Right after a refresh, in the closed part: GOTO_INIT needs no refresh of its own (one
	 * there would be bad), only the one that closes INIT_FS.
	 */
	k_msleep(5);
	zassert_ok(wdt_disable(dev));
	zassert_equal(fs26_emul_window_ms(fs26), 0);
	zassert_equal(counts().bad_timing, before.bad_timing);
	zassert_equal(counts().goto_init_refused, before.goto_init_refused);
	zassert_equal(counts().good_refreshes - before.good_refreshes, 1, "closing refresh only");

	/* A different window and reaction after a disable. */
	zassert_ok(wdt_install_timeout(dev, &c));
	zassert_ok(wdt_setup(dev, 0));
	zassert_equal(fs26_emul_window_ms(fs26), 64);
	zassert_equal(fs26_emul_reg(fs26, FS26_FS_I_WD_CFG) & WD_FS_REACTION_MASK,
		      WD_FS_REACTION_FS0B);
	for (int i = 0; i < 10; i++) {
		k_msleep(48);
		zassert_ok(wdt_feed(dev, 0));
	}
	zassert_equal(counts().bad_timing, before.bad_timing);
	zassert_equal(counts().rstb_events, before.rstb_events);
}

ZTEST(fs26_driver, test_10_goto_init_refused_after_a_bad_refresh)
{
	/* The chip refuses GOTO_INIT after a bad refresh: one good refresh, and the second try. */
	struct wdt_timeout_cfg c = window(128, 256, WDT_FLAG_RESET_SOC);
	struct fs26_emul_counts before;

	zassert_ok(wdt_disable(dev));
	zassert_ok(wdt_install_timeout(dev, &c));
	zassert_ok(wdt_setup(dev, 0));
	k_msleep(150);
	fs26_emul_corrupt_next_answer(fs26);
	zassert_equal(wdt_feed(dev, 0), -EIO);

	before = counts();
	zassert_ok(wdt_disable(dev));
	zassert_equal(fs26_emul_window_ms(fs26), 0);
	zassert_equal(counts().goto_init_refused - before.goto_init_refused, 1);
	zassert_equal(counts().bad_timing, before.bad_timing);
	zassert_equal(counts().rstb_events, before.rstb_events);
}

ZTEST_SUITE(fs26_driver, NULL, NULL, NULL, NULL, NULL);

#endif /* !keep-fail-safe-config */
