/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * NXP FS26 emulator (see fs26_emul.h).
 */

#define DT_DRV_COMPAT nxp_fs26_sbc

#include <zephyr/drivers/watchdog/wdt_nxp_fs26_sbc_emul.h>

#include <string.h>
#include <zephyr/device.h>
#include <zephyr/drivers/emul.h>
#include <zephyr/drivers/spi.h>
#include <zephyr/drivers/spi_emul.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/crc.h>

#include "wdt_nxp_fs26.h"

/* Bits fs26.c names itself (not in Zephyr's header). */
#define SAFE_IOS_1_EXT_RSTB   BIT(15)
#define SAFE_IOS_1_RSTB_EVENT BIT(12)
#define SAFE_IOS_1_RSTB_DIAG  BIT(11)
#define SAFE_IOS_1_FS0B_SNS   BIT(8)
#define SAFE_IOS_1_FS0B_DIAG  BIT(7)
#define SAFE_IOS_1_FS1B_DIAG  BIT(3)
#define SAFE_IOS_1_W1C                                                                             \
	(SAFE_IOS_1_EXT_RSTB | SAFE_IOS_1_RSTB_EVENT | SAFE_IOS_1_RSTB_DIAG |                      \
	 SAFE_IOS_1_FS0B_DIAG | SAFE_IOS_1_FS1B_DIAG)
#define DIAG1_W1C                                                                                  \
	(BAD_WD_DATA | BAD_WD_TIMING | ABIST2_PASS | ABIST2_DONE | SPI_FS_CLK | SPI_FS_REQ |       \
	 SPI_FS_CRC | FS_OSC_DRIFT)
#define M_WIO_FLG_WU_CLR BIT(15)
#define LP_REQ_PRE_LPOFF 0xA5U
#define LP_REQ_GO_LPOFF  0x5AU

#define INIT_FS_TIMEOUT_MS 256
#define FIRST_TOKEN        0x5AB2U /* DS 22.6.1: the token after power-on */

struct fs26_emul_data {
	uint16_t reg[0x60]; /* plain storage for what has no behaviour of its own */
	uint8_t state;
	bool debug;
	bool absent;
	bool corrupt_next_answer;
	bool reg_corrupt;
	bool fs0b_released;
	bool last_refresh_good;
	uint16_t token;
	uint16_t diag1;
	uint16_t safe_ios1;
	uint16_t m_status;
	uint8_t wd_err_cnt;
	uint8_t rfr_cnt;
	uint8_t flt_err_cnt;
	uint16_t wdw_active; /* FS_WDW_DURATION in effect (the written one applies at INIT close) */
	int64_t window_start_ms;
	int64_t init_entered_ms;
	int64_t pre_lpoff_ms; /* -1: no 0xA5 pending */
	struct fs26_emul_counts n;
	struct fs26_emul_lpoff lpoff;
};

static const uint16_t period_ms[16] = {0,  1,  2,  3,  4,   6,   8,   12,
				       16, 24, 32, 64, 128, 256, 512, 1024};
/* Closed part of the window in 1/16ths, per WDW_DC (31.25, 37.5, 50, 62.5, 68.75 %). */
static const uint8_t closed_16ths[8] = {5, 6, 8, 10, 11, 8, 8, 8};

static uint32_t window_ms(const struct fs26_emul_data *d)
{
	return period_ms[(d->wdw_active & WDW_PERIOD_MASK) >> WDW_PERIOD_SHIFT];
}

static uint32_t closed_ms(const struct fs26_emul_data *d)
{
	return (window_ms(d) * closed_16ths[(d->wdw_active & WDW_DC_MASK) >> WDW_DC_SHIFT]) / 16U;
}

static bool watchdog_running(const struct fs26_emul_data *d)
{
	return !d->debug && (d->state == FS_STATES_NORMAL) && (window_ms(d) != 0U);
}

/* DS 22.6.1, written out from the data sheet's steps rather than taken from
 * wdt_nxp_fs26_sbc_proto.h.
 */
static uint16_t expected_answer(uint16_t token)
{
	uint32_t v = ((uint32_t)token * 4U) + 6U;

	v -= 4U;
	v = ~v;
	return (uint16_t)(v >> 2);
}

/* DS 22.11.4: token bits reversed, inverted, low 13 bits; selector in 15:13. */
static uint16_t expected_release(uint16_t token, uint16_t sel)
{
	uint16_t rev = 0;

	for (unsigned int i = 0; i < 16U; i++) {
		if ((token & BIT(i)) != 0U) {
			rev |= BIT(15U - i);
		}
	}
	return (uint16_t)((sel << 13) | ((uint16_t)~rev & 0x1FFFU));
}

static uint16_t next_token(uint16_t t)
{
	/* Any fresh value will do: the firmware must read the token each time. */
	t ^= (uint16_t)(t << 7);
	t ^= (uint16_t)(t >> 9);
	t ^= (uint16_t)(t << 8);
	return (t == 0U) ? FIRST_TOKEN : t;
}

static uint8_t wd_err_limit(const struct fs26_emul_data *d)
{
	static const uint8_t lim[4] = {8, 6, 4, 2};

	return lim[(d->reg[FS26_FS_I_WD_CFG] & WD_ERR_LIMIT_MASK) >> WD_ERR_LIMIT_SHIFT];
}

static uint8_t rfr_limit(const struct fs26_emul_data *d)
{
	static const uint8_t lim[4] = {6, 4, 2, 1};

	return lim[(d->reg[FS26_FS_I_WD_CFG] & WD_RFR_LIMIT_MASK) >> WD_RFR_LIMIT_SHIFT];
}

static void rstb_reaction(struct fs26_emul_data *d)
{
	d->n.rstb_events++;
	d->safe_ios1 |= SAFE_IOS_1_RSTB_EVENT;
	d->fs0b_released = false;
	if (d->flt_err_cnt < 15U) {
		d->flt_err_cnt++;
	}
}

static void bad_refresh(struct fs26_emul_data *d, bool timing)
{
	if (timing) {
		d->n.bad_timing++;
		d->diag1 |= BAD_WD_TIMING;
	} else {
		d->n.bad_data++;
		d->diag1 |= BAD_WD_DATA;
	}
	d->last_refresh_good = false;
	d->rfr_cnt = 0;
	d->wd_err_cnt += 2U;
	if (d->wd_err_cnt >= wd_err_limit(d)) {
		d->wd_err_cnt = 0;
		rstb_reaction(d);
	}
}

static void good_refresh(struct fs26_emul_data *d)
{
	d->n.good_refreshes++;
	d->last_refresh_good = true;
	d->token = next_token(d->token);
	/* Measured: -1 per good refresh (b b g b: no reaction; b b g b b: reaction). */
	if (d->wd_err_cnt > 0U) {
		d->wd_err_cnt--;
	}
	/* The fault error counter: -1 for a good refresh once the refresh counter is at its limit
	 * (data sheet, as described for WDT_NXP_FS26_REFRESH_COUNTER_LIMIT; not measured). A bad
	 * refresh resets the refresh counter.
	 */
	if (d->rfr_cnt >= rfr_limit(d)) {
		d->rfr_cnt = 0;
		if (d->flt_err_cnt > 0U) {
			d->flt_err_cnt--;
		}
	} else {
		d->rfr_cnt++;
	}
}

/* Time passes between frames: windows that ended unrefreshed, an INIT_FS left open. */
static void advance(struct fs26_emul_data *d, int64_t now)
{
	if ((d->state == FS_STATES_INIT_FS) && !d->debug &&
	    ((now - d->init_entered_ms) > INIT_FS_TIMEOUT_MS)) {
		d->n.init_timeouts++;
		rstb_reaction(d);
		d->init_entered_ms = now;
	}
	while (watchdog_running(d) && (now > (d->window_start_ms + (int64_t)window_ms(d)))) {
		bad_refresh(d, true);
		d->window_start_ms += window_ms(d);
	}
}

/* Nothing was due while the watchdog was inactive: without an answer for a whole window,
 * the next one may come at once.
 */
static void leave_debug(struct fs26_emul_data *d, int64_t now)
{
	d->debug = false;
	if ((now - d->window_start_ms) > (int64_t)window_ms(d)) {
		d->window_start_ms = now - (int64_t)closed_ms(d);
	}
}

static bool pair_ok(const struct fs26_emul_data *d, uint8_t addr)
{
	return (uint16_t)(d->reg[addr] ^ d->reg[addr + 1U]) == 0xFFFFU;
}

static void close_init(struct fs26_emul_data *d, int64_t now)
{
	static const uint8_t pairs[] = {FS26_FS_I_OVUV_SAFE_REACTION1,
					FS26_FS_I_OVUV_SAFE_REACTION2,
					FS26_FS_I_WD_CFG,
					FS26_FS_I_SAFE_INPUTS,
					FS26_FS_I_FSSM,
					FS26_FS_WDW_DURATION};

	for (size_t i = 0; i < ARRAY_SIZE(pairs); i++) {
		if (!pair_ok(d, pairs[i])) {
			d->reg_corrupt = true;
		}
	}
	d->wdw_active = d->reg[FS26_FS_WDW_DURATION];
	d->state = FS_STATES_NORMAL;
	d->window_start_ms = now;
}

static void answer(struct fs26_emul_data *d, uint16_t v, int64_t now)
{
	bool data_ok = (v == expected_answer(d->token)) && !d->corrupt_next_answer;

	d->corrupt_next_answer = false;
	if (d->debug) {
		/* DEBUG mode: answers are not judged, but still start the next window. */
		d->token = next_token(d->token);
		d->window_start_ms = now;
		return;
	}
	if (d->state == FS_STATES_INIT_FS) {
		/* The INIT_FS window is open throughout; the first good refresh closes it. */
		if (!data_ok) {
			bad_refresh(d, false);
			return;
		}
		good_refresh(d);
		close_init(d, now);
		return;
	}
	if (window_ms(d) != 0U && ((now - d->window_start_ms) < (int64_t)closed_ms(d))) {
		bad_refresh(d, true);
	} else if (!data_ok) {
		bad_refresh(d, false);
	} else {
		good_refresh(d);
	}
	d->window_start_ms = now; /* any answer starts the next window */
}

static bool init_only(uint8_t addr)
{
	return (addr >= FS26_FS_I_OVUV_SAFE_REACTION1) && (addr <= FS26_FS_NOT_WDW_DURATION);
}

static void write_reg(struct fs26_emul_data *d, uint8_t addr, uint16_t v, int64_t now)
{
	if (init_only(addr)) {
		if (d->state != FS_STATES_INIT_FS) {
			d->n.init_writes_refused++;
			return;
		}
		d->reg[addr] = v;
		return;
	}
	switch (addr) {
	case FS26_FS_WD_ANSWER:
		answer(d, v, now);
		break;
	case FS26_FS_DIAG_SAFETY1:
		d->diag1 &= (uint16_t)~(v & DIAG1_W1C);
		break;
	case FS26_FS_SAFE_IOS_1:
		d->safe_ios1 &= (uint16_t)~(v & SAFE_IOS_1_W1C);
		if ((v & FS_GOTO_INIT) != 0U) {
			if ((d->state == FS_STATES_INIT_FS) || !d->last_refresh_good) {
				d->n.goto_init_refused++;
			} else {
				d->state = FS_STATES_INIT_FS;
				d->init_entered_ms = now;
			}
		}
		break;
	case FS26_FS_RELEASE_FS0B_FS1B:
		if ((d->flt_err_cnt == 0U) && !d->debug && (d->state != FS_STATES_INIT_FS) &&
		    (v == expected_release(d->token, 0x3U))) {
			d->fs0b_released = true;
		} else {
			d->n.release_refused++;
		}
		break;
	case FS26_FS_STATES:
		if (((v & EXIT_DBG_MODE) != 0U) && d->debug) {
			leave_debug(d, now);
		}
		break;
	case FS26_FS_LP_REQ:
		if (v == LP_REQ_PRE_LPOFF) {
			d->pre_lpoff_ms = now;
		} else if ((v == LP_REQ_GO_LPOFF) && (d->pre_lpoff_ms >= 0) &&
			   ((now - d->pre_lpoff_ms) <= 10)) {
			d->lpoff = (struct fs26_emul_lpoff){
				.requested = true,
				.m_wio_cfg = d->reg[FS26_M_WIO_CFG],
				.m_ldt_ctrl = d->reg[FS26_M_LDT_CTRL],
				.m_ldt_cfg2 = d->reg[FS26_M_LDT_CFG2],
				.m_ldt_cfg3 = d->reg[FS26_M_LDT_CFG3],
				.m_memory0 = d->reg[FS26_M_MEMORY0],
			};
			d->pre_lpoff_ms = -1;
		} else {
			d->pre_lpoff_ms = -1;
		}
		break;
	case FS26_M_WIO_FLG:
		if ((v & M_WIO_FLG_WU_CLR) != 0U) {
			d->reg[addr] &= (uint16_t)~0x0F00U; /* the wake event */
		}
		break;
	case FS26_M_TSD_FLG:
	case FS26_M_REG_FLG:
	case FS26_M_VSUP_FLG:
	case FS26_M_COM_FLG:
	case FS26_FS_OVUV_REG_STATUS:
	case FS26_FS_DIAG_SAFETY2:
		d->reg[addr] &= (uint16_t)~v; /* W1C */
		break;
	case FS26_M_STATUS:
	case FS26_FS_WD_TOKEN:
	case FS26_FS_GRL_FLAGS:
		break; /* read-only */
	default:
		d->reg[addr] = v;
		break;
	}
}

static uint16_t read_reg(const struct fs26_emul_data *d, uint8_t addr)
{
	switch (addr) {
	case FS26_FS_STATES:
		return (uint16_t)(d->state | (d->debug ? DBG_MODE : 0U) |
				  (d->reg_corrupt ? REG_CORRUPT : 0U));
	case FS26_FS_WD_TOKEN:
		return d->token;
	case FS26_FS_GRL_FLAGS:
		return (uint16_t)(((d->diag1 & (BAD_WD_DATA | BAD_WD_TIMING)) != 0U) ? FS_WD_G
										     : 0U);
	case FS26_FS_DIAG_SAFETY1:
		return (uint16_t)(d->diag1 | ABIST1_PASS | LBIST_STATUS_OK);
	case FS26_FS_SAFE_IOS_1:
		return (uint16_t)(d->safe_ios1 | (d->fs0b_released ? SAFE_IOS_1_FS0B_SNS : 0U));
	case FS26_FS_I_FSSM:
		return (uint16_t)((d->reg[addr] & ~FLT_ERR_CNT_MASK) | d->flt_err_cnt);
	case FS26_FS_I_WD_CFG:
		/* As read on the chip: bits 3:0 stay 0 (the error counter is not visible there),
		 * bits 6:4 follow good refreshes.
		 */
		return (uint16_t)((d->reg[addr] & ~0x7FU) | ((d->rfr_cnt & 0x7U) << 4));
	case FS26_M_STATUS:
		return d->m_status;
	default:
		return d->reg[addr];
	}
}

static uint8_t frame_crc(uint32_t f)
{
	uint8_t b[3] = {(uint8_t)(f >> 24), (uint8_t)(f >> 16), (uint8_t)(f >> 8)};

	return crc8(b, sizeof(b), 0x1D, 0xFF, false);
}

static int io(const struct emul *e, const struct spi_config *config, const struct spi_buf_set *tx,
	      const struct spi_buf_set *rx)
{
	struct fs26_emul_data *d = e->data;
	const uint8_t *t;
	uint8_t *r;
	uint32_t f;
	uint32_t out;
	int64_t now = k_uptime_get();

	ARG_UNUSED(config);
	if ((tx == NULL) || (rx == NULL) || (tx->count != 1U) || (rx->count != 1U) ||
	    (tx->buffers[0].len != 4U) || (rx->buffers[0].len != 4U)) {
		return -EINVAL; /* fs26.c sends one 4-byte frame per transfer */
	}
	t = tx->buffers[0].buf;
	r = rx->buffers[0].buf;
	if (d->absent) {
		memset(r, 0, 4);
		return 0;
	}

	advance(d, now);
	f = ((uint32_t)t[0] << 24) | ((uint32_t)t[1] << 16) | ((uint32_t)t[2] << 8) | t[3];
	uint8_t addr = (uint8_t)FS26_GET_REG_ADDR(f);
	uint16_t value = 0;

	if (frame_crc(f) != t[3]) {
		d->n.crc_errors++;
		d->diag1 |= SPI_FS_CRC;
	} else if (addr >= ARRAY_SIZE(d->reg)) {
		d->diag1 |= SPI_FS_REQ;
	} else if ((f & FS26_RW) != 0U) {
		write_reg(d, addr, (uint16_t)FS26_GET_DATA(f), now);
		value = read_reg(d, addr);
	} else {
		value = read_reg(d, addr);
	}

	/* Answer: device status, the register, CRC (DS 15.8). */
	out = FS26_M_AVAL | FS26_FS_EN | FS26_SET_DATA(value);
	r[0] = (uint8_t)(out >> 24);
	r[1] = (uint8_t)(out >> 16);
	r[2] = (uint8_t)(out >> 8);
	r[3] = frame_crc(out);
	return 0;
}

static const struct spi_emul_api api = {.io = io};

void fs26_emul_reset(const struct emul *e, const struct fs26_emul_boot *boot)
{
	struct fs26_emul_data *d = e->data;
	int64_t now = k_uptime_get();

	memset(d, 0, sizeof(*d));
	/* z-loader's Zephyr driver: INIT_FS closed with the window disabled, FS0B not released.
	 * Its FS_I_ registers: defaults with their complements.
	 */
	d->reg[FS26_FS_I_NOT_OVUV_SAFE_REACTION1] = 0xFFFF;
	d->reg[FS26_FS_I_NOT_OVUV_SAFE_REACTION2] = 0xFFFF;
	d->reg[FS26_FS_I_WD_CFG] = WD_ERR_LIMIT_6 | WD_RFR_LIMIT_6 | WD_FS_REACTION_RSTB_FS0B;
	d->reg[FS26_FS_I_NOT_WD_CFG] = (uint16_t)~d->reg[FS26_FS_I_WD_CFG];
	d->reg[FS26_FS_I_NOT_SAFE_INPUTS] = 0xFFFF;
	d->reg[FS26_FS_I_NOT_FSSM] = 0xFFFF;
	d->reg[FS26_FS_WDW_DURATION] = WDW_PERIOD_DISABLE | WDW_DC_50_50;
	d->reg[FS26_FS_NOT_WDW_DURATION] = (uint16_t)~d->reg[FS26_FS_WDW_DURATION];
	d->wdw_active = d->reg[FS26_FS_WDW_DURATION];
	d->state = FS_STATES_NORMAL;
	d->token = FIRST_TOKEN;
	d->last_refresh_good = true;
	d->window_start_ms = now;
	d->pre_lpoff_ms = -1;
	if (boot != NULL) {
		d->debug = boot->debug_mode;
		d->flt_err_cnt = boot->flt_err_cnt;
		d->reg[FS26_M_WIO_FLG] = boot->m_wio_flg;
		d->reg[FS26_M_MEMORY0] = boot->m_memory0;
		d->safe_ios1 = boot->safe_ios1 & SAFE_IOS_1_W1C;
		d->diag1 = boot->diag1_flags & DIAG1_W1C;
		d->m_status = boot->m_status;
	}
}

void fs26_emul_set_absent(const struct emul *e, bool absent)
{
	((struct fs26_emul_data *)e->data)->absent = absent;
}

void fs26_emul_corrupt_next_answer(const struct emul *e)
{
	((struct fs26_emul_data *)e->data)->corrupt_next_answer = true;
}

void fs26_emul_fault(const struct emul *e)
{
	struct fs26_emul_data *d = e->data;

	d->fs0b_released = false;
	if (d->flt_err_cnt < 15U) {
		d->flt_err_cnt++;
	}
}

void fs26_emul_set_debug(const struct emul *e, bool debug)
{
	struct fs26_emul_data *d = e->data;

	if (debug) {
		d->debug = true;
	} else if (d->debug) {
		leave_debug(d, k_uptime_get());
	}
}

void fs26_emul_set_m_status(const struct emul *e, uint16_t m_status)
{
	((struct fs26_emul_data *)e->data)->m_status = m_status;
}

uint8_t fs26_emul_state(const struct emul *e)
{
	return ((struct fs26_emul_data *)e->data)->state;
}

uint32_t fs26_emul_window_ms(const struct emul *e)
{
	return window_ms(e->data);
}

bool fs26_emul_fs0b_released(const struct emul *e)
{
	return ((struct fs26_emul_data *)e->data)->fs0b_released;
}

bool fs26_emul_reg_corrupt(const struct emul *e)
{
	return ((struct fs26_emul_data *)e->data)->reg_corrupt;
}

uint8_t fs26_emul_flt_err_cnt(const struct emul *e)
{
	return ((struct fs26_emul_data *)e->data)->flt_err_cnt;
}

uint16_t fs26_emul_reg(const struct emul *e, uint8_t addr)
{
	return ((struct fs26_emul_data *)e->data)->reg[addr];
}

void fs26_emul_counts(const struct emul *e, struct fs26_emul_counts *out)
{
	struct fs26_emul_data *d = e->data;

	advance(d, k_uptime_get()); /* windows that ended since the last frame count too */
	*out = d->n;
}

void fs26_emul_lpoff(const struct emul *e, struct fs26_emul_lpoff *out)
{
	*out = ((struct fs26_emul_data *)e->data)->lpoff;
}

static int emul_init(const struct emul *e, const struct device *parent)
{
	ARG_UNUSED(parent);
	fs26_emul_reset(e, NULL);
	return 0;
}

/* Under the device the nxp,fs26-sbc driver defines for the same node. */
#define FS26_EMUL_DEFINE(inst)                                                                     \
	static struct fs26_emul_data emul_data_##inst;                                             \
	EMUL_DT_INST_DEFINE(inst, emul_init, &emul_data_##inst, NULL, &api, NULL);

DT_INST_FOREACH_STATUS_OKAY(FS26_EMUL_DEFINE)
