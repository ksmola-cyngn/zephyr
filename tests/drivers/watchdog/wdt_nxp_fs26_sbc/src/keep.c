/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * keep-fail-safe-config (keep.overlay): the driver parks and runs the watchdog, and leaves
 * the fail-safe reactions as the chip holds them, whatever the devicetree says.
 */

#include <zephyr/device.h>
#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/ztest.h>

#include <zephyr/drivers/watchdog/wdt_nxp_fs26_sbc_emul.h>
#include "wdt_nxp_fs26.h"

#define NODE DT_NODELABEL(fs26_wdt)

#if DT_PROP(NODE, keep_fail_safe_config)

static const struct device *const dev = DEVICE_DT_GET(NODE);
static const struct emul *fs26 = EMUL_DT_GET(NODE);

static const uint8_t kept[] = {
	FS26_FS_I_OVUV_SAFE_REACTION1, FS26_FS_I_NOT_OVUV_SAFE_REACTION1,
	FS26_FS_I_OVUV_SAFE_REACTION2, FS26_FS_I_NOT_OVUV_SAFE_REACTION2,
	FS26_FS_I_WD_CFG,              FS26_FS_I_NOT_WD_CFG,
	FS26_FS_I_FSSM,                FS26_FS_I_NOT_FSSM,
};

static void check_kept(const uint16_t *before)
{
	for (size_t i = 0; i < ARRAY_SIZE(kept); i++) {
		zassert_equal(fs26_emul_reg(fs26, kept[i]), before[i], "register 0x%02x written",
			      kept[i]);
	}
}

ZTEST(fs26_keep, test_disable_and_setup_leave_the_reactions)
{
	struct wdt_timeout_cfg c = {.window = {.min = 80, .max = 256},
				    .flags = WDT_FLAG_RESET_NONE};
	uint16_t before[ARRAY_SIZE(kept)];

	for (size_t i = 0; i < ARRAY_SIZE(kept); i++) {
		before[i] = fs26_emul_reg(fs26, kept[i]);
	}

	/* What a boot loader does: INIT_FS closed with the window disabled. */
	zassert_ok(wdt_disable(dev));
	zassert_equal(fs26_emul_window_ms(fs26), 0);
	zassert_equal(fs26_emul_reg(fs26, FS26_FS_I_SAFE_INPUTS),
		      FCCU_CFG_NO_MONITORING | ERRMON_ACK_TIME_32MS, "board wiring, always set");
	zassert_false(fs26_emul_reg_corrupt(fs26));
	check_kept(before);

	/* A running window as well, its reaction (RESET_NONE) not written either. */
	zassert_ok(wdt_install_timeout(dev, &c));
	zassert_ok(wdt_setup(dev, 0));
	zassert_equal(fs26_emul_window_ms(fs26), 256);
	zassert_false(fs26_emul_reg_corrupt(fs26));
	check_kept(before);
	zassert_ok(wdt_disable(dev));
}

ZTEST_SUITE(fs26_keep, NULL, NULL, NULL, NULL, NULL);

#endif /* keep-fail-safe-config */
