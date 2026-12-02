/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * NXP FS26 safety SBC driver ("nxp,fs26-sbc"; API in
 * include/zephyr/drivers/watchdog/wdt_nxp_fs26_sbc.h).
 *
 * SPI: 32-bit frames, four bytes MSB first; CRC-8 (0x1D, seed 0xFF) over bits 31:8. Main
 * registers (0x00-0x19) and fail-safe registers (0x40-0x59, bit 31 set by the address
 * encoding of wdt_nxp_fs26.h) use the same frame. Register facts: FS26 data sheet Rev. 3
 * (sections 15, 17, 18, 21, 22), AN14492, and wdt_nxp_fs26.h, shared with the nxp,fs26-wdog
 * driver.
 *
 * The window: a refresh is good in the open part of the window, which starts at the previous
 * refresh plus the closed part, and bad after the period. Every refresh this driver makes,
 * through wdt_feed() or its own (before GOTO_INIT, before LPOFF), waits for the open part,
 * so the caller only has to feed within the period.
 */

#define DT_DRV_COMPAT nxp_fs26_sbc

#include <zephyr/drivers/watchdog/wdt_nxp_fs26_sbc.h>
#include <errno.h>
#include <zephyr/device.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/watchdog.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "wdt_nxp_fs26_sbc_proto.h"
#include "wdt_nxp_fs26.h"

LOG_MODULE_REGISTER(fs26_sbc, CONFIG_WDT_LOG_LEVEL);

/* --- bits not in Zephyr's header (DS 17, 18.19) ------------------------------------------ */

#define M_STATUS_WK1_S BIT(10)
#define M_STATUS_WK2_S BIT(11)

#define M_WIO_CFG_WK1WUEN  BIT(0)
#define M_WIO_CFG_WK2WUEN  BIT(1)
#define M_WIO_CFG_LDTWUEN  BIT(4)
#define M_WIO_CFG_WAKE1POL BIT(8) /* 1: low level wakes */
#define M_WIO_CFG_WAKE2POL BIT(9)

#define M_WIO_FLG_WU_CLR     BIT(15)
#define M_WIO_FLG_WUEVENT(v) (((v) >> 8) & 0xFU)

#define M_LDT_CTRL_EN       BIT(1)
#define M_LDT_CTRL_FNCT(f)  (((f) & 0x7U) << 4)
#define LDT_FNCT_WAKE_IN_LP 3U /* F4: count in low power, wake at the wake-up value; 1 s steps */

#define FS_LP_REQ_PRE_LPOFF 0xA5U
#define FS_LP_REQ_GO_LPOFF  0x5AU

#define SAFE_IOS_1_RSTB_DIAG BIT(11)
#define SAFE_IOS_1_FS0B_DIAG BIT(7)
#define SAFE_IOS_1_FS1B_DIAG BIT(3)
#define SAFE_IOS_1_W1C                                                                             \
	(FS26_SBC_SAFE_IOS_1_EXT_RSTB | FS26_SBC_SAFE_IOS_1_RSTB_EVENT | SAFE_IOS_1_RSTB_DIAG |    \
	 SAFE_IOS_1_FS0B_DIAG | SAFE_IOS_1_FS1B_DIAG)

/* All W1C diagnostic bits of FS_DIAG_SAFETY1. */
#define DIAG1_W1C                                                                                  \
	(BAD_WD_DATA | BAD_WD_TIMING | ABIST2_PASS | ABIST2_DONE | SPI_FS_CLK | SPI_FS_REQ |       \
	 SPI_FS_CRC | FS_OSC_DRIFT)

/* FS_I_SAFE_INPUTS: no FCCU monitoring, ERRMON acknowledge 32 ms. */
#define I_SAFE_INPUTS (FCCU_CFG_NO_MONITORING | ERRMON_ACK_TIME_32MS)

#define INIT_FS_CLOSE_TIMEOUT_MS 50  /* GOTO_INIT to INIT_FS */
#define OPEN_MARGIN_MS           16  /* past the closed part, for clock differences */
#define LPOFF_WAIT_MS            150 /* power should be gone well within this */

/* --- devicetree configuration ----------------------------------------------------------- */

struct fs26_sbc_config {
	struct spi_dt_spec spi;
	uint16_t ovuv_reaction1;
	uint16_t ovuv_reaction2;
	uint16_t wd_limits; /* FS_I_WD_CFG without the reaction */
	uint16_t fssm;      /* FS_I_FSSM */
	bool keep_fail_safe_config;
};

struct fs26_sbc_data {
	struct k_mutex lock;
	/* The window in effect, and the one wdt_install_timeout() asked for (applies at setup). */
	uint32_t period_ms;
	uint32_t closed_ms;
	uint16_t wdw_pending;
	uint32_t pending_period_ms;
	uint32_t pending_closed_ms;
	uint16_t wd_reaction;
	bool installed;
	int64_t last_refresh_ms;
	bool boot_captured;
	struct fs26_sbc_boot_info boot;
	uint16_t stale_wd; /* BAD_WD_* found at boot and not yet cleared (refresh_with_records()) */
	uint32_t refreshes;
	uint32_t bad_refreshes;
	uint32_t spi_errors;
};

/* --- SPI frames -------------------------------------------------------------------------- */

static int xfer(const struct device *dev, uint8_t addr, bool write, uint16_t data,
		uint16_t *rx_data)
{
	const struct fs26_sbc_config *cfg = dev->config;
	struct fs26_sbc_data *d = dev->data;
	uint32_t frame = FS26_SET_REG_ADDR(addr) | FS26_SET_DATA(data) | (write ? FS26_RW : 0U);
	uint8_t tx[4] = {(uint8_t)(frame >> 24), (uint8_t)(frame >> 16), (uint8_t)(frame >> 8), 0};
	uint8_t rx[4];
	const struct spi_buf txb = {.buf = tx, .len = 4};
	const struct spi_buf rxb = {.buf = rx, .len = 4};
	const struct spi_buf_set txs = {.buffers = &txb, .count = 1};
	const struct spi_buf_set rxs = {.buffers = &rxb, .count = 1};
	int rc;

	tx[3] = fs26_frame_crc(frame);
	rc = spi_transceive_dt(&cfg->spi, &txs, &rxs);
	if (rc == 0) {
		if (fs26_frame_crc(((uint32_t)rx[0] << 24) | ((uint32_t)rx[1] << 16) |
				   ((uint32_t)rx[2] << 8)) != rx[3]) {
			rc = -EIO;
		} else if (rx_data != NULL) {
			*rx_data = ((uint16_t)rx[1] << 8) | rx[2];
		}
	}
	if (rc != 0) {
		d->spi_errors++;
	}
	return rc;
}

static int rd(const struct device *dev, uint8_t addr, uint16_t *v)
{
	return xfer(dev, addr, false, 0, v);
}

static int wr(const struct device *dev, uint8_t addr, uint16_t v)
{
	return xfer(dev, addr, true, v, NULL);
}

/** An INIT_FS register and its complement. */
static int wr_pair(const struct device *dev, uint8_t addr, uint16_t v)
{
	int rc = wr(dev, addr, v);

	return (rc != 0) ? rc : wr(dev, addr + 1U, (uint16_t)~v);
}

/* --- boot records ------------------------------------------------------------------------ */

/** Before the first change this driver makes. Lock held. */
static int capture_boot(const struct device *dev)
{
	struct fs26_sbc_data *d = dev->data;
	struct fs26_sbc_boot_info *b = &d->boot;
	int rc = 0;

	if (d->boot_captured) {
		return 0;
	}
	rc |= rd(dev, FS26_FS_STATES, &b->fs_states);
	if (rc != 0) {
		return -EIO; /* no answer: try again next time */
	}
	rc |= rd(dev, FS26_M_WIO_FLG, &b->m_wio_flg);
	rc |= rd(dev, FS26_M_MEMORY0, &b->m_memory0);
	rc |= rd(dev, FS26_M_MEMORY1, &b->m_memory1);
	rc |= rd(dev, FS26_FS_SAFE_IOS_1, &b->safe_ios1);
	rc |= rd(dev, FS26_FS_DIAG_SAFETY1, &b->diag_safety1);
	if (rc != 0) {
		return -EIO;
	}
	b->wake_event = (enum fs26_sbc_wake_event)M_WIO_FLG_WUEVENT(b->m_wio_flg);
	b->bist_ok = (b->diag_safety1 & (ABIST1_PASS_MASK | LBIST_STATUS_MASK)) ==
		     (ABIST1_PASS | LBIST_STATUS_OK);
	d->boot_captured = true;
	/* A bad refresh before this boot (the one that had the chip reset us, say) stays flagged.
	 * It is left for whoever runs next to read - a loader must not erase why the chip reset
	 * the MCU - and cleared only by fs26_sbc_clear_boot_flags(). Until then wd_refresh() can
	 * see only a bad refresh of a kind not already flagged (refresh_with_records()).
	 */
	d->stale_wd = b->diag_safety1 & (BAD_WD_DATA | BAD_WD_TIMING);
	return 0;
}

/* --- watchdog ---------------------------------------------------------------------------- */

/** Until the open part of the window. Lock held: nobody else refreshes meanwhile. */
static void wait_open_window(const struct device *dev)
{
	struct fs26_sbc_data *d = dev->data;

	if (d->period_ms != 0U) {
		int64_t open = d->last_refresh_ms + d->closed_ms + OPEN_MARGIN_MS;

		int64_t now = k_uptime_get();

		/* Relative, so it builds without CONFIG_TIMEOUT_64BIT (z-loader turns it off). */
		if (now < open) {
			k_sleep(K_MSEC(open - now));
		}
	}
}

/**
 * Refresh while BAD_WD_* from before this boot are still flagged. The flags are records here,
 * not ours to clear, so only a bad refresh of a kind not already flagged can be seen: the
 * watchdog error counter would tell, but FS_I_WD_CFG[3:0] reads 0 on the chip (measured on the
 * MR-CANHUBK3: 0 right after flagged bad answers). The chip still resets the MCU at its error
 * limit. Lock held, window open.
 */
static int refresh_with_records(const struct device *dev)
{
	struct fs26_sbc_data *d = dev->data;
	uint16_t token;
	uint16_t d1 = 0;
	int rc;

	rc = rd(dev, FS26_FS_WD_TOKEN, &token);
	if (rc == 0) {
		rc = wr(dev, FS26_FS_WD_ANSWER, fs26_wd_answer(token));
		d->last_refresh_ms = k_uptime_get();
	}
	if (rc == 0) {
		rc = rd(dev, FS26_FS_DIAG_SAFETY1, &d1);
	}
	if (rc != 0) {
		return rc;
	}
	d->refreshes++;
	if ((d1 & (BAD_WD_DATA | BAD_WD_TIMING) & ~d->stale_wd) != 0U) {
		d->bad_refreshes++;
		LOG_ERR("bad watchdog refresh (%s)",
			((d1 & BAD_WD_DATA & ~d->stale_wd) != 0U) ? "data" : "timing");
		return -EIO;
	}
	return 0;
}

/** Challenger refresh in the open window, then check the chip took it. Lock held. */
static int wd_refresh(const struct device *dev)
{
	struct fs26_sbc_data *d = dev->data;
	uint16_t token;
	uint16_t grl;
	int rc;

	wait_open_window(dev);
	if (d->stale_wd != 0U) {
		return refresh_with_records(dev);
	}
	rc = rd(dev, FS26_FS_WD_TOKEN, &token);
	if (rc == 0) {
		rc = wr(dev, FS26_FS_WD_ANSWER, fs26_wd_answer(token));
		d->last_refresh_ms = k_uptime_get();
	}
	if (rc == 0) {
		rc = rd(dev, FS26_FS_GRL_FLAGS, &grl);
	}
	if (rc != 0) {
		return rc;
	}
	d->refreshes++;
	if ((grl & FS_WD_G_MASK) != 0U) {
		uint16_t d1 = 0;

		(void)rd(dev, FS26_FS_DIAG_SAFETY1, &d1);
		(void)wr(dev, FS26_FS_DIAG_SAFETY1, d1 & (BAD_WD_DATA | BAD_WD_TIMING));
		d->bad_refreshes++;
		LOG_ERR("bad watchdog refresh (%s)",
			((d1 & BAD_WD_DATA) != 0U) ? "data" : "timing");
		return -EIO;
	}
	return 0;
}

static int wait_state(const struct device *dev, uint8_t want, int timeout_ms)
{
	int64_t end = k_uptime_get() + timeout_ms;
	uint16_t s = 0;

	do {
		if ((rd(dev, FS26_FS_STATES, &s) == 0) && ((s & FS_STATES_MASK) == want)) {
			return 0;
		}
		k_busy_wait(200);
	} while (k_uptime_get() < end);
	return -ETIMEDOUT;
}

/**
 * Back to INIT_FS from any later state. The chip takes GOTO_INIT after a good refresh (DS
 * 22.4), which the last one normally was - the previous image's, if this boot has not
 * refreshed yet. A refresh first would land blind in that image's window, often in its closed
 * part, and count as bad: so GOTO_INIT straight away, as NXP's driver does, and a refresh and
 * a second try only if it was refused.
 */
static int goto_init(const struct device *dev)
{
	uint16_t s;
	int rc = rd(dev, FS26_FS_STATES, &s);

	if (rc != 0) {
		return rc;
	}
	if ((s & FS_STATES_MASK) == FS_STATES_INIT_FS) {
		return 0;
	}
	rc = wr(dev, FS26_FS_SAFE_IOS_1, FS_GOTO_INIT);
	if (rc == 0) {
		rc = wait_state(dev, FS_STATES_INIT_FS, INIT_FS_CLOSE_TIMEOUT_MS);
	}
	if (rc != -ETIMEDOUT) {
		return rc;
	}
	(void)wd_refresh(dev);
	rc = wr(dev, FS26_FS_SAFE_IOS_1, FS_GOTO_INIT);
	return (rc != 0) ? rc : wait_state(dev, FS_STATES_INIT_FS, INIT_FS_CLOSE_TIMEOUT_MS);
}

/** The INIT_FS registers with window @p wdw, then the closing refresh. Lock held. */
static int configure(const struct device *dev, uint16_t wdw, uint32_t period_ms, uint32_t closed_ms)
{
	const struct fs26_sbc_config *cfg = dev->config;
	struct fs26_sbc_data *d = dev->data;
	uint16_t s;
	int rc = 0;

	/* FS_DIAG_SAFETY1 is left alone: what it holds is the boot's record (clear_boot_flags). */
	if (!cfg->keep_fail_safe_config) {
		rc |= wr_pair(dev, FS26_FS_I_OVUV_SAFE_REACTION1, cfg->ovuv_reaction1);
		rc |= wr_pair(dev, FS26_FS_I_OVUV_SAFE_REACTION2, cfg->ovuv_reaction2);
		rc |= wr_pair(dev, FS26_FS_I_WD_CFG, cfg->wd_limits | d->wd_reaction);
		rc |= wr_pair(dev, FS26_FS_I_FSSM, cfg->fssm);
	}
	/* What the board wires to the FCCU inputs, not a reaction: always set. */
	rc |= wr_pair(dev, FS26_FS_I_SAFE_INPUTS, I_SAFE_INPUTS);
	rc |= wr_pair(dev, FS26_FS_WDW_DURATION, wdw);
	/* Fail-safe interrupts: bad refreshes only. Main side: none. */
	rc |= wr(dev, FS26_FS_INTB_MASK, (uint16_t)~BAD_WD_M);
	if (rc != 0) {
		return -EIO;
	}

	/* The first good refresh closes INIT_FS (its window is open throughout); the new window
	 * runs from it.
	 */
	d->period_ms = 0;
	rc = wd_refresh(dev);
	d->period_ms = period_ms;
	d->closed_ms = closed_ms;
	if (rc != 0) {
		return rc;
	}
	rc = rd(dev, FS26_FS_STATES, &s);
	if (rc != 0) {
		return rc;
	}
	if ((s & FS_STATES_MASK) == FS_STATES_INIT_FS) {
		LOG_ERR("INIT_FS did not close (FS_STATES 0x%04x)", s);
		return -EIO;
	}
	if ((s & REG_CORRUPT_MASK) != 0U) {
		LOG_ERR("INIT_FS register corruption detected");
		return -EIO;
	}
	return 0;
}

/* --- watchdog API ------------------------------------------------------------------------ */

static const uint16_t period_table_ms[16] = {0,  1,  2,  3,  4,   6,   8,   12,
					     16, 24, 32, 64, 128, 256, 512, 1024};
/* Closed part per WDW_DC, in 1/16ths of the period (31.25 to 68.75 %). */
static const uint8_t closed_16ths[5] = {5, 6, 8, 10, 11};

static int fs26_install_timeout(const struct device *dev, const struct wdt_timeout_cfg *t)
{
	struct fs26_sbc_data *d = dev->data;
	uint16_t period = 0;
	uint16_t dc = UINT16_MAX;

	if ((t->callback != NULL) || d->installed) {
		return (t->callback != NULL) ? -ENOTSUP : -ENOMEM;
	}
	for (uint16_t i = 1; i < ARRAY_SIZE(period_table_ms); i++) {
		if (t->window.max == period_table_ms[i]) {
			period = i;
		}
	}
	for (uint16_t i = 0; (period != 0U) && (i < ARRAY_SIZE(closed_16ths)); i++) {
		if ((t->window.min * 16U) == (t->window.max * closed_16ths[i])) {
			dc = i;
		}
	}
	if ((period == 0U) || (dc == UINT16_MAX)) {
		return -EINVAL;
	}
	switch (t->flags & WDT_FLAG_RESET_MASK) {
	case WDT_FLAG_RESET_SOC:
		d->wd_reaction = WD_FS_REACTION_RSTB_FS0B;
		break;
	case WDT_FLAG_RESET_NONE:
		d->wd_reaction = WD_FS_REACTION_FS0B;
		break;
	default:
		return -ENOTSUP;
	}
	d->wdw_pending = (uint16_t)((period << WDW_PERIOD_SHIFT) | (dc << WDW_DC_SHIFT) |
				    WDW_RECOVERY_DISABLE);
	d->pending_period_ms = t->window.max;
	d->pending_closed_ms = t->window.min;
	d->installed = true;
	return 0;
}

static int fs26_setup(const struct device *dev, uint8_t options)
{
	struct fs26_sbc_data *d = dev->data;
	int rc;

	if (options != 0U) {
		return -ENOTSUP; /* the chip does not know the MCU's sleep or debug state */
	}
	if (!d->installed) {
		return -EINVAL;
	}
	k_mutex_lock(&d->lock, K_FOREVER);
	rc = capture_boot(dev);
	if (rc == 0) {
		rc = goto_init(dev);
	}
	if (rc == 0) {
		rc = configure(dev, d->wdw_pending, d->pending_period_ms, d->pending_closed_ms);
	}
	k_mutex_unlock(&d->lock);
	if (rc == 0) {
		LOG_INF("watchdog window %u ms, closed %u ms", d->period_ms, d->closed_ms);
	}
	return rc;
}

static int fs26_disable(const struct device *dev)
{
	struct fs26_sbc_data *d = dev->data;
	int rc;

	k_mutex_lock(&d->lock, K_FOREVER);
	rc = capture_boot(dev);
	if (rc == 0) {
		rc = goto_init(dev);
	}
	if (rc == 0) {
		rc = configure(dev, WDW_PERIOD_DISABLE | WDW_RECOVERY_DISABLE, 0, 0);
	}
	if (rc == 0) {
		d->installed = false;
	}
	k_mutex_unlock(&d->lock);
	return rc;
}

static int fs26_feed(const struct device *dev, int channel_id)
{
	struct fs26_sbc_data *d = dev->data;
	int rc;

	if (channel_id != 0) {
		return -EINVAL;
	}
	k_mutex_lock(&d->lock, K_FOREVER);
	rc = wd_refresh(dev);
	k_mutex_unlock(&d->lock);
	return rc;
}

static DEVICE_API(wdt, fs26_sbc_wdt_api) = {
	.setup = fs26_setup,
	.disable = fs26_disable,
	.install_timeout = fs26_install_timeout,
	.feed = fs26_feed,
};

/* --- device-specific API ----------------------------------------------------------------- */

int fs26_sbc_get_status(const struct device *dev, struct fs26_sbc_status *out)
{
	struct fs26_sbc_data *d = dev->data;
	uint16_t v = 0;
	int rc = 0;

	*out = (struct fs26_sbc_status){0};
	k_mutex_lock(&d->lock, K_FOREVER);
	(void)capture_boot(dev);
	rc |= rd(dev, FS26_FS_STATES, &v);
	out->fs_state = v & FS_STATES_MASK;
	out->debug_mode = (v & DBG_MODE_MASK) != 0U;
	out->reg_corrupt = (v & REG_CORRUPT_MASK) != 0U;
	rc |= rd(dev, FS26_FS_I_FSSM, &v);
	out->flt_err_cnt = v & FLT_ERR_CNT_MASK;
	rc |= rd(dev, FS26_FS_GRL_FLAGS, &out->grl_flags);
	rc |= rd(dev, FS26_FS_DIAG_SAFETY1, &out->diag_safety1);
	rc |= rd(dev, FS26_FS_OVUV_REG_STATUS, &out->ovuv_status);
	rc |= rd(dev, FS26_M_STATUS, &out->m_status);
	rc |= rd(dev, FS26_FS_SAFE_IOS_1, &out->safe_ios1);
	out->fs0b_released = (out->safe_ios1 & FS26_SBC_SAFE_IOS_1_FS0B_SNS) != 0U;
	out->refreshes = d->refreshes;
	out->bad_refreshes = d->bad_refreshes;
	out->spi_errors = d->spi_errors;
	k_mutex_unlock(&d->lock);
	return (rc != 0) ? -EIO : 0;
}

int fs26_sbc_get_boot_info(const struct device *dev, struct fs26_sbc_boot_info *out)
{
	struct fs26_sbc_data *d = dev->data;
	int rc;

	k_mutex_lock(&d->lock, K_FOREVER);
	rc = capture_boot(dev);
	*out = d->boot;
	k_mutex_unlock(&d->lock);
	return rc;
}

int fs26_sbc_clear_boot_flags(const struct device *dev)
{
	static const uint8_t m_flg[] = {FS26_M_TSD_FLG, FS26_M_REG_FLG, FS26_M_VSUP_FLG,
					FS26_M_COM_FLG};
	struct fs26_sbc_data *d = dev->data;
	uint16_t v;
	int rc;

	k_mutex_lock(&d->lock, K_FOREVER);
	rc = capture_boot(dev);
	if (rc != 0) {
		k_mutex_unlock(&d->lock);
		return rc;
	}
	for (size_t i = 0; i < ARRAY_SIZE(m_flg); i++) {
		if ((rd(dev, m_flg[i], &v) == 0) && (v != 0U)) {
			LOG_INF("main flags reg 0x%02x: 0x%04x (cleared)", m_flg[i], v);
			rc |= wr(dev, m_flg[i], 0xFFFF);
		}
	}
	if ((rd(dev, FS26_FS_OVUV_REG_STATUS, &v) == 0) && (v != 0U)) {
		LOG_INF("OVUV status 0x%04x (cleared)", v);
		rc |= wr(dev, FS26_FS_OVUV_REG_STATUS, 0xFFFF);
	}
	rc |= wr(dev, FS26_FS_SAFE_IOS_1, SAFE_IOS_1_W1C);
	if ((rd(dev, FS26_FS_DIAG_SAFETY1, &v) == 0) && ((v & DIAG1_W1C) != 0U)) {
		LOG_INF("DIAG_SAFETY1 0x%04x (cleared)", v);
	}
	rc |= wr(dev, FS26_FS_DIAG_SAFETY1, DIAG1_W1C);
	if (rc == 0) {
		d->stale_wd = 0;
	}
	rc |= wr(dev, FS26_FS_DIAG_SAFETY2, 0x00E2); /* FCCU12/1/2 and ERRMON flags */
	rc |= wr(dev, FS26_M_WIO_FLG, M_WIO_FLG_WU_CLR);
	k_mutex_unlock(&d->lock);
	return (rc != 0) ? -EIO : 0;
}

int fs26_sbc_exit_debug(const struct device *dev)
{
	struct fs26_sbc_data *d = dev->data;
	uint16_t v;
	int rc;

	k_mutex_lock(&d->lock, K_FOREVER);
	rc = capture_boot(dev);
	if (rc == 0) {
		rc = rd(dev, FS26_FS_STATES, &v);
	}
	if (rc == 0) {
		rc = wr(dev, FS26_FS_STATES, v | EXIT_DBG_MODE);
	}
	k_mutex_unlock(&d->lock);
	return rc;
}

int fs26_sbc_release_fs0b(const struct device *dev)
{
	struct fs26_sbc_data *d = dev->data;
	uint16_t v;
	uint16_t token;
	int rc;

	k_mutex_lock(&d->lock, K_FOREVER);
	rc = capture_boot(dev);
	if (rc == 0) {
		rc = rd(dev, FS26_FS_STATES, &v);
	}
	if ((rc == 0) && ((v & DBG_MODE_MASK) != 0U)) {
		rc = -EBUSY;
	}
	if (rc == 0) {
		rc = rd(dev, FS26_FS_I_FSSM, &v);
	}
	if ((rc == 0) && ((v & FLT_ERR_CNT_MASK) != 0U)) {
		rc = -EBUSY;
	}
	if (rc == 0) {
		rc = rd(dev, FS26_FS_WD_TOKEN, &token);
	}
	if (rc == 0) {
		rc = wr(dev, FS26_FS_RELEASE_FS0B_FS1B,
			fs26_release_word(token, FS26_RELEASE_FS0B));
	}
	if (rc == 0) {
		rc = rd(dev, FS26_FS_SAFE_IOS_1, &v);
	}
	if ((rc == 0) && ((v & FS26_SBC_SAFE_IOS_1_FS0B_SNS) == 0U)) {
		rc = -EIO;
	}
	k_mutex_unlock(&d->lock);
	return rc;
}

int fs26_sbc_wake_levels(const struct device *dev, uint8_t *high)
{
	struct fs26_sbc_data *d = dev->data;
	uint16_t m = 0;
	int rc;

	k_mutex_lock(&d->lock, K_FOREVER);
	rc = rd(dev, FS26_M_STATUS, &m);
	k_mutex_unlock(&d->lock);
	*high = (((m & M_STATUS_WK1_S) != 0U) ? FS26_SBC_WAKE1 : 0U) |
		(((m & M_STATUS_WK2_S) != 0U) ? FS26_SBC_WAKE2 : 0U);
	return rc;
}

int fs26_sbc_memory_write(const struct device *dev, uint8_t idx, uint16_t value)
{
	struct fs26_sbc_data *d = dev->data;
	int rc;

	if (idx > 1U) {
		return -EINVAL;
	}
	k_mutex_lock(&d->lock, K_FOREVER);
	rc = capture_boot(dev);
	if (rc == 0) {
		rc = wr(dev, (idx == 0U) ? FS26_M_MEMORY0 : FS26_M_MEMORY1, value);
	}
	k_mutex_unlock(&d->lock);
	return rc;
}

int fs26_sbc_lpoff(const struct device *dev, const struct fs26_sbc_lpoff_cfg *c)
{
	struct fs26_sbc_data *d = dev->data;
	uint16_t wio = 0;
	int rc = 0;

	if ((c->timer_s > 0xFFFFFFU) ||
	    ((c->wake_pins | c->active_low) & ~(FS26_SBC_WAKE1 | FS26_SBC_WAKE2)) != 0U) {
		return -EINVAL;
	}
	if ((c->wake_pins & FS26_SBC_WAKE1) != 0U) {
		wio |= M_WIO_CFG_WK1WUEN |
		       (((c->active_low & FS26_SBC_WAKE1) != 0U) ? M_WIO_CFG_WAKE1POL : 0U);
	}
	if ((c->wake_pins & FS26_SBC_WAKE2) != 0U) {
		wio |= M_WIO_CFG_WK2WUEN |
		       (((c->active_low & FS26_SBC_WAKE2) != 0U) ? M_WIO_CFG_WAKE2POL : 0U);
	}

	k_mutex_lock(&d->lock, K_FOREVER);
	rc |= capture_boot(dev);
	rc |= wr(dev, FS26_M_LDT_CTRL, 0); /* stop, and reset the counter */
	if (c->timer_s != 0U) {
		wio |= M_WIO_CFG_LDTWUEN;
		rc |= wr(dev, FS26_M_LDT_CTRL,
			 M_LDT_CTRL_FNCT(LDT_FNCT_WAKE_IN_LP)); /* SEL 0: the wake value */
		rc |= wr(dev, FS26_M_LDT_CFG2, (uint16_t)(c->timer_s & 0xFFFFU));
		rc |= wr(dev, FS26_M_LDT_CFG3, (uint16_t)((c->timer_s >> 16) & 0xFFU));
		rc |= wr(dev, FS26_M_LDT_CTRL,
			 M_LDT_CTRL_FNCT(LDT_FNCT_WAKE_IN_LP) | M_LDT_CTRL_EN);
	}
	rc |= wr(dev, FS26_M_WIO_CFG, wio);
	rc |= wr(dev, FS26_M_WIO_FLG, M_WIO_FLG_WU_CLR);
	if (rc != 0) {
		k_mutex_unlock(&d->lock);
		return -EIO;
	}

	/* A good refresh in the open window, then the two keys well inside their 10 ms. */
	(void)wd_refresh(dev);
	rc = wr(dev, FS26_FS_LP_REQ, FS_LP_REQ_PRE_LPOFF);
	if (rc == 0) {
		rc = wr(dev, FS26_FS_LP_REQ, FS_LP_REQ_GO_LPOFF);
	}

	/* Power should go now. Anything after this is a failure, and must end well before the
	 * window that refresh opened runs out: busy, so nothing else runs meanwhile.
	 */
	k_busy_wait(LPOFF_WAIT_MS * 1000);
	k_mutex_unlock(&d->lock);
	return (rc != 0) ? rc : -EIO;
}

#ifdef CONFIG_WDT_NXP_FS26_SBC_BENCH
int fs26_sbc_bench_bad_answer(const struct device *dev)
{
	struct fs26_sbc_data *d = dev->data;
	uint16_t token;
	uint16_t d1 = 0;
	int rc;

	k_mutex_lock(&d->lock, K_FOREVER);
	wait_open_window(dev);
	rc = rd(dev, FS26_FS_WD_TOKEN, &token);
	if (rc == 0) {
		LOG_WRN("bench: wrong watchdog answer");
		rc = wr(dev, FS26_FS_WD_ANSWER, (uint16_t)~fs26_wd_answer(token));
		d->last_refresh_ms = k_uptime_get();
	}
	if (rc == 0) {
		rc = rd(dev, FS26_FS_DIAG_SAFETY1, &d1);
	}
	if ((rc == 0) && ((d1 & BAD_WD_DATA) != 0U) && (d->stale_wd == 0U)) {
		(void)wr(dev, FS26_FS_DIAG_SAFETY1,
			 BAD_WD_DATA); /* as wd_refresh() does with its own */
	}
	k_mutex_unlock(&d->lock);
	if (rc != 0) {
		return rc;
	}
	return ((d1 & BAD_WD_DATA) != 0U) ? 0 : -EIO;
}

int fs26_sbc_bench_read(const struct device *dev, uint8_t addr, uint16_t *v)
{
	struct fs26_sbc_data *d = dev->data;
	int rc;

	k_mutex_lock(&d->lock, K_FOREVER);
	rc = rd(dev, addr, v);
	k_mutex_unlock(&d->lock);
	return rc;
}
#endif

/* --- device ------------------------------------------------------------------------------ */

static int fs26_sbc_init(const struct device *dev)
{
	const struct fs26_sbc_config *cfg = dev->config;
	struct fs26_sbc_data *d = dev->data;

	k_mutex_init(&d->lock);
	/* Nothing on the chip yet: what it recorded before this boot is read by the first call. */
	return spi_is_ready_dt(&cfg->spi) ? 0 : -ENODEV;
}

#define WD_ERR_LIMIT(n)                                                                            \
	((n) == 8   ? WD_ERR_LIMIT_8                                                               \
	 : (n) == 6 ? WD_ERR_LIMIT_6                                                               \
	 : (n) == 4 ? WD_ERR_LIMIT_4                                                               \
		    : WD_ERR_LIMIT_2)
#define WD_RFR_LIMIT(n)                                                                            \
	((n) == 6   ? WD_RFR_LIMIT_6                                                               \
	 : (n) == 4 ? WD_RFR_LIMIT_4                                                               \
	 : (n) == 2 ? WD_RFR_LIMIT_2                                                               \
		    : WD_RFR_LIMIT_1)
#define FLT_ERR_LIMIT(n)                                                                           \
	((n) == 2   ? FLT_ERR_CNT_LIMIT_2                                                          \
	 : (n) == 6 ? FLT_ERR_CNT_LIMIT_6                                                          \
	 : (n) == 8 ? FLT_ERR_CNT_LIMIT_8                                                          \
		    : FLT_ERR_CNT_LIMIT_12)

/* FS_I_FSSM: a fault error counter at its intermediate value asserts RSTB and FS0B. */
#define FS26_SBC_DEFINE(inst)                                                                      \
	static const struct fs26_sbc_config fs26_sbc_config_##inst = {                             \
		.spi = SPI_DT_SPEC_INST_GET(inst, SPI_OP_MODE_CONTROLLER | SPI_MODE_CPHA |         \
							  SPI_WORD_SET(8)),                        \
		.ovuv_reaction1 = DT_INST_PROP(inst, ovuv_reaction1),                              \
		.ovuv_reaction2 = DT_INST_PROP(inst, ovuv_reaction2),                              \
		.wd_limits = WD_ERR_LIMIT(DT_INST_PROP(inst, wd_error_limit)) |                    \
			     WD_RFR_LIMIT(DT_INST_PROP(inst, wd_refresh_limit)),                   \
		.fssm = FLT_ERR_LIMIT(DT_INST_PROP(inst, fault_error_limit)) |                     \
			FLT_ERR_REACTION_RSTB_FS0B |                                               \
			(DT_INST_PROP(inst, clock_monitor_disable) ? CLK_MON_DIS : 0) |            \
			(DT_INST_PROP(inst, rstb_8s_timer_disable) ? DIS8S : 0),                   \
		.keep_fail_safe_config = DT_INST_PROP(inst, keep_fail_safe_config),                \
	};                                                                                         \
	static struct fs26_sbc_data fs26_sbc_data_##inst;                                          \
	DEVICE_DT_INST_DEFINE(inst, fs26_sbc_init, NULL, &fs26_sbc_data_##inst,                    \
			      &fs26_sbc_config_##inst, POST_KERNEL,                                \
			      CONFIG_WDT_NXP_FS26_SBC_INIT_PRIORITY, &fs26_sbc_wdt_api);

DT_INST_FOREACH_STATUS_OKAY(FS26_SBC_DEFINE)
