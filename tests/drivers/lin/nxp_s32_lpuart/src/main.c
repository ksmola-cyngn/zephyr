/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * The NXP LPUART LIN driver against its LPUART emulator: a commander and a responder on one
 * bus, and a third, bare LPUART that listens to the bus (and sometimes talks on it) through
 * the registers, to check what the driver puts on the wire and how it takes faults.
 */

#include <string.h>

#include <zephyr/drivers/lin.h>
#include <zephyr/kernel.h>
#include <zephyr/ztest.h>

#include "lin_nxp_s32_lpuart_emul.h"

#define CMD_NODE DT_NODELABEL(lin0)
#define RSP_NODE DT_NODELABEL(lin1)
#define CMD_BASE DT_REG_ADDR(CMD_NODE)
#define SPY_BASE 0x40340000U
#define CLK_HZ   DT_PROP(DT_NODELABEL(lin_clk), clock_frequency)

#define BAUD     19200U
#define BIT_NS   (NSEC_PER_SEC / BAUD)

/* LPUART registers and bits the spy uses */
#define REG_BAUD    0x10U
#define REG_STAT    0x14U
#define REG_CTRL    0x18U
#define REG_DATA    0x1CU
#define STAT_LBKFE  BIT(0)
#define STAT_TDRE   BIT(23)
#define STAT_BRK13  BIT(26)
#define CTRL_RE     BIT(18)
#define CTRL_TE     BIT(19)
#define CTRL_RIE    BIT(21)
#define DATA_LINBRK BIT(10)
#define DATA_RXEMPT BIT(12)
#define DATA_FRETSC BIT(13)

static const struct device *const cmd = DEVICE_DT_GET(CMD_NODE);
static const struct device *const rsp = DEVICE_DT_GET(RSP_NODE);

/* --- events ------------------------------------------------------------------------------ */

struct logged {
	const struct device *dev;
	struct lin_event evt;
};

static struct logged evlog[32];
static atomic_t evcount;
static K_SEM_DEFINE(ev_sem, 0, 64);

enum rsp_action {
	RSP_NOTHING,
	RSP_READ,
	RSP_RESPOND,
};

static enum rsp_action rsp_action;
static struct lin_msg rsp_msg;
static uint8_t corrupt_after_header; /* 0: don't */

static void record(const struct device *dev, const struct lin_event *evt)
{
	atomic_val_t i = atomic_inc(&evcount);

	if (i < ARRAY_SIZE(evlog)) {
		evlog[i].dev = dev;
		evlog[i].evt = *evt;
	}
	k_sem_give(&ev_sem);
}

static void cmd_cb(const struct device *dev, const struct lin_event *evt, void *user_data)
{
	ARG_UNUSED(user_data);

	if (evt->type == LIN_EVT_TX_HEADER && corrupt_after_header != 0U) {
		lin_lpuart_emul_corrupt_next_tx(CMD_BASE, corrupt_after_header);
		corrupt_after_header = 0U;
	}
	record(dev, evt);
}

static void rsp_cb(const struct device *dev, const struct lin_event *evt, void *user_data)
{
	ARG_UNUSED(user_data);

	if (evt->type == LIN_EVT_RX_HEADER) {
		rsp_msg.id = lin_get_frame_id(evt->header.pid);
		if (rsp_action == RSP_READ) {
			zassert_ok(lin_read(dev, &rsp_msg, K_FOREVER));
		} else if (rsp_action == RSP_RESPOND) {
			zassert_ok(lin_response(dev, &rsp_msg, K_FOREVER));
		}
	}
	record(dev, evt);
}

/* Wait for @p type from @p dev; NULL if it doesn't come within @p ms. */
static const struct lin_event *wait_event(const struct device *dev, enum lin_event_type type,
					  int ms)
{
	int64_t end = k_uptime_get() + ms;

	for (;;) {
		for (atomic_val_t i = 0; i < MIN(atomic_get(&evcount), ARRAY_SIZE(evlog)); i++) {
			if (evlog[i].dev == dev && evlog[i].evt.type == type) {
				return &evlog[i].evt;
			}
		}
		if (k_uptime_get() >= end) {
			return NULL;
		}
		(void)k_sem_take(&ev_sem, K_MSEC(1));
	}
}

static bool saw_event(const struct device *dev, enum lin_event_type type)
{
	return wait_event(dev, type, 0) != NULL;
}

/* --- the spy: a bare LPUART on the bus --------------------------------------------------- */

static uint32_t spy_rx[64];
static atomic_t spy_n;

static void spy_isr(const struct device *dev)
{
	ARG_UNUSED(dev);

	for (uint32_t d = lin_lpuart_emul_read(SPY_BASE, REG_DATA); !(d & DATA_RXEMPT);
	     d = lin_lpuart_emul_read(SPY_BASE, REG_DATA)) {
		atomic_val_t i = atomic_inc(&spy_n);

		if (i < ARRAY_SIZE(spy_rx)) {
			spy_rx[i] = d;
		}
	}
	/* drop the break, framing and overrun flags */
	lin_lpuart_emul_write(SPY_BASE, REG_STAT, 0x800F0000U | STAT_LBKFE | STAT_BRK13);
}

static void spy_setup(void)
{
	/* Same bit rate as the driver chose */
	zassert_ok(lin_lpuart_emul_attach(SPY_BASE, CLK_HZ, spy_isr, NULL));
	lin_lpuart_emul_write(SPY_BASE, REG_BAUD, lin_lpuart_emul_read(CMD_BASE, REG_BAUD));
	lin_lpuart_emul_write(SPY_BASE, REG_STAT, STAT_LBKFE | STAT_BRK13);
	lin_lpuart_emul_write(SPY_BASE, REG_CTRL, CTRL_TE | CTRL_RE | CTRL_RIE);
}

static void spy_send(uint32_t data_reg)
{
	while (!(lin_lpuart_emul_read(SPY_BASE, REG_STAT) & STAT_TDRE)) {
		k_usleep(20);
	}
	lin_lpuart_emul_write(SPY_BASE, REG_DATA, data_reg);
}

static void spy_header(uint8_t pid)
{
	spy_send(DATA_FRETSC); /* break */
	k_usleep(1000);        /* break and delimiter */
	spy_send(0x55);
	spy_send(pid);
}

/* --- reference arithmetic, written independently of the driver ---------------------------- */

static uint8_t ref_checksum(bool enhanced, uint8_t pid, const uint8_t *d, size_t n)
{
	uint32_t sum = enhanced ? pid : 0U;

	for (size_t i = 0; i < n; i++) {
		sum += d[i];
	}
	while (sum > 0xFFU) {
		sum = (sum & 0xFFU) + (sum >> 8);
	}
	return (uint8_t)(0xFFU - sum);
}

static uint8_t ref_pid(uint8_t id)
{
	uint8_t b[6];

	for (int i = 0; i < 6; i++) {
		b[i] = (id >> i) & 1U;
	}
	return id | ((b[0] ^ b[1] ^ b[2] ^ b[4]) << 6) | ((1U ^ b[1] ^ b[3] ^ b[4] ^ b[5]) << 7);
}

/* --- fixture ------------------------------------------------------------------------------ */

static void start_both(lin_config_flags_t cmd_flags)
{
	const struct lin_config cc = {
		.mode = LIN_MODE_COMMANDER, .baudrate = BAUD, .break_len = 13,
		.break_delimiter_len = 1, .flags = cmd_flags,
	};
	const struct lin_config rc = {
		.mode = LIN_MODE_RESPONDER, .baudrate = BAUD, .break_len = 11,
		.break_delimiter_len = 1, .flags = LIN_BUS_CONFLICT_DETECTION,
	};

	zassert_ok(lin_configure(cmd, &cc));
	zassert_ok(lin_configure(rsp, &rc));
	zassert_ok(lin_set_event_callback(cmd, cmd_cb, NULL));
	zassert_ok(lin_set_event_callback(rsp, rsp_cb, NULL));
	zassert_ok(lin_start(rsp));
	zassert_ok(lin_start(cmd));
	spy_setup();
}

static void before(void *f)
{
	ARG_UNUSED(f);
	(void)lin_stop(cmd);
	(void)lin_stop(rsp);
	memset(evlog, 0, sizeof(evlog));
	atomic_clear(&evcount);
	k_sem_reset(&ev_sem);
	atomic_clear(&spy_n);
	memset(&rsp_msg, 0, sizeof(rsp_msg));
	rsp_action = RSP_NOTHING;
	corrupt_after_header = 0U;
	lin_lpuart_emul_set_connected(CMD_BASE, true);
	start_both(0);
	k_msleep(2); /* the idle preamble after TE */
	atomic_clear(&spy_n);
}

static void after(void *f)
{
	ARG_UNUSED(f);
	(void)lin_stop(cmd);
	(void)lin_stop(rsp);
}

/* --- tests ------------------------------------------------------------------------------- */

ZTEST(lin_nxp_s32_lpuart, test_reference_arithmetic)
{
	/* LIN 2.2A, 2.8.3: PID 0x4A, data 0x55 0x93 0xE5 → enhanced checksum 0xE6 */
	static const uint8_t d[] = {0x55, 0x93, 0xE5};

	zassert_equal(ref_checksum(true, 0x4A, d, sizeof(d)), 0xE6);
	for (uint8_t id = 0; id < 64; id++) {
		zassert_equal(ref_pid(id), lin_compute_pid(id), "id %u", id);
	}
}

ZTEST(lin_nxp_s32_lpuart, test_wire_bytes)
{
	struct lin_msg m = {.id = 0x10, .data_len = 4, .checksum_type = LIN_CHECKSUM_ENHANCED,
			    .data = {0xDE, 0xAD, 0xBE, 0xEF}};
	uint8_t pid = ref_pid(0x10);
	uint32_t want[] = {DATA_FRETSC, 0x55 | DATA_LINBRK, pid, 0xDE, 0xAD, 0xBE, 0xEF,
			   ref_checksum(true, pid, m.data, 4)};

	rsp_action = RSP_READ;
	rsp_msg.data_len = 4;
	rsp_msg.checksum_type = LIN_CHECKSUM_ENHANCED;

	zassert_ok(lin_send(cmd, &m, K_MSEC(100)));
	zassert_not_null(wait_event(cmd, LIN_EVT_TX_DATA, 100));
	zassert_not_null(wait_event(rsp, LIN_EVT_RX_DATA, 100));
	k_msleep(2);

	zassert_equal(atomic_get(&spy_n), ARRAY_SIZE(want), "%ld bytes on the wire",
		      atomic_get(&spy_n));
	for (size_t i = 0; i < ARRAY_SIZE(want); i++) {
		zassert_equal(spy_rx[i], want[i], "byte %u: 0x%x, want 0x%x", i, spy_rx[i],
			      want[i]);
	}
	zassert_mem_equal(rsp_msg.data, m.data, 4);
}

ZTEST(lin_nxp_s32_lpuart, test_all_lengths_both_ways)
{
	for (int enh = 0; enh <= 1; enh++) {
		for (uint8_t len = 1; len <= LIN_MAX_DLEN; len++) {
			struct lin_msg m = {.id = 0x20 + len, .data_len = len,
					    .checksum_type = enh ? LIN_CHECKSUM_ENHANCED
								 : LIN_CHECKSUM_CLASSIC};
			const struct lin_event *e;

			for (uint8_t i = 0; i < len; i++) {
				m.data[i] = (uint8_t)(0xF0U + 37U * i + len);
			}

			/* commander → responder */
			before(NULL);
			rsp_action = RSP_READ;
			rsp_msg.data_len = len;
			rsp_msg.checksum_type = m.checksum_type;
			zassert_ok(lin_send(cmd, &m, K_MSEC(100)));
			e = wait_event(rsp, LIN_EVT_RX_DATA, 100);
			zassert_not_null(e, "len %u enh %d: no RX_DATA", len, enh);
			zassert_equal(e->status, 0);
			zassert_equal(e->data.bytes_received, len);
			zassert_mem_equal(rsp_msg.data, m.data, len);
			zassert_not_null(wait_event(cmd, LIN_EVT_TX_DATA, 100));

			/* responder → commander */
			before(NULL);
			rsp_action = RSP_RESPOND;
			rsp_msg = m;
			m.id = 0x30 + len;
			memset(m.data, 0, sizeof(m.data));
			zassert_ok(lin_receive(cmd, &m, K_MSEC(100)));
			e = wait_event(cmd, LIN_EVT_RX_DATA, 100);
			zassert_not_null(e, "len %u enh %d: commander got nothing", len, enh);
			zassert_equal(e->status, 0);
			zassert_mem_equal(m.data, rsp_msg.data, len);
			zassert_not_null(wait_event(rsp, LIN_EVT_TX_DATA, 100));
		}
	}
}

ZTEST(lin_nxp_s32_lpuart, test_header_only)
{
	struct lin_msg m = {.id = 0x3C, .data_len = 0, .checksum_type = LIN_CHECKSUM_CLASSIC};

	zassert_ok(lin_send(cmd, &m, K_MSEC(100)));
	zassert_not_null(wait_event(cmd, LIN_EVT_TX_HEADER, 100));
	zassert_not_null(wait_event(rsp, LIN_EVT_RX_HEADER, 100));
	k_msleep(2);
	zassert_equal(atomic_get(&spy_n), 3);
	/* the bus is free again */
	zassert_ok(lin_send(cmd, &m, K_MSEC(100)));
}

ZTEST(lin_nxp_s32_lpuart, test_late_read)
{
	struct lin_msg m = {.id = 0x05, .data_len = 8, .checksum_type = LIN_CHECKSUM_CLASSIC,
			    .data = {1, 2, 3, 4, 5, 6, 7, 8}};
	struct lin_msg r = {.data_len = 8, .checksum_type = LIN_CHECKSUM_CLASSIC};
	const struct lin_event *e;

	zassert_ok(lin_send(cmd, &m, K_MSEC(100)));
	zassert_not_null(wait_event(cmd, LIN_EVT_TX_DATA, 100));
	/* The data is all in by now; asking for it afterwards still works. */
	zassert_ok(lin_read(rsp, &r, K_MSEC(100)));
	e = wait_event(rsp, LIN_EVT_RX_DATA, 10);
	zassert_not_null(e);
	zassert_mem_equal(r.data, m.data, 8);
}

ZTEST(lin_nxp_s32_lpuart, test_bad_checksum)
{
	struct lin_msg m = {.id = 0x11, .data_len = 2, .checksum_type = LIN_CHECKSUM_CLASSIC};
	const struct lin_event *e;

	zassert_ok(lin_stop(rsp));
	zassert_ok(lin_receive(cmd, &m, K_MSEC(100)));
	zassert_not_null(wait_event(cmd, LIN_EVT_TX_HEADER, 50));
	spy_send(0x12);
	spy_send(0x34);
	spy_send((uint8_t)(ref_checksum(false, 0, (uint8_t[]){0x12, 0x34}, 2) ^ 0x01));
	e = wait_event(cmd, LIN_EVT_ERR, 50);
	zassert_not_null(e);
	zassert_equal(e->error_flags, LIN_ERR_INVALID_CHECKSUM);
	zassert_false(saw_event(cmd, LIN_EVT_RX_DATA));
}

ZTEST(lin_nxp_s32_lpuart, test_parity_error)
{
	const struct lin_event *e;

	zassert_ok(lin_stop(cmd));
	spy_header(ref_pid(0x10) ^ 0x80);
	e = wait_event(rsp, LIN_EVT_ERR, 50);
	zassert_not_null(e);
	zassert_equal(e->error_flags, LIN_ERR_PARITY);
	zassert_false(saw_event(rsp, LIN_EVT_RX_HEADER));

	/* and a good header after it is taken */
	spy_header(ref_pid(0x10));
	zassert_not_null(wait_event(rsp, LIN_EVT_RX_HEADER, 50));
}

ZTEST(lin_nxp_s32_lpuart, test_no_response)
{
	struct lin_msg m = {.id = 0x12, .data_len = 8, .checksum_type = LIN_CHECKSUM_CLASSIC};
	const struct lin_event *e;
	int64_t t0;

	zassert_ok(lin_stop(rsp));

	zassert_ok(lin_receive(cmd, &m, K_MSEC(30)));
	e = wait_event(cmd, LIN_EVT_RX_DATA, 100);
	zassert_not_null(e);
	zassert_equal(e->status, -EAGAIN);

	/* Even K_FOREVER ends, after the longest frame (~10 ms at 19200). */
	before(NULL);
	zassert_ok(lin_stop(rsp));
	t0 = k_uptime_get();
	zassert_ok(lin_receive(cmd, &m, K_FOREVER));
	e = wait_event(cmd, LIN_EVT_RX_DATA, 100);
	zassert_not_null(e);
	zassert_equal(e->status, -EAGAIN);
	zassert_between_inclusive(k_uptime_get() - t0, 9, 20);
	zassert_ok(lin_send(cmd, &m, K_MSEC(100)), "not free after the timeout");
}

ZTEST(lin_nxp_s32_lpuart, test_collision)
{
	struct lin_msg m = {.id = 0x13, .data_len = 4, .checksum_type = LIN_CHECKSUM_CLASSIC,
			    .data = {0xFF, 0xFF, 0xFF, 0xFF}};
	const struct lin_event *e;

	before(NULL);
	(void)lin_stop(cmd);
	(void)lin_stop(rsp);
	start_both(LIN_BUS_CONFLICT_DETECTION);
	rsp_action = RSP_READ;
	rsp_msg.data_len = 4;
	rsp_msg.checksum_type = LIN_CHECKSUM_CLASSIC;

	corrupt_after_header = 0x7F; /* someone pulls the bus low on a data byte */
	zassert_ok(lin_send(cmd, &m, K_MSEC(100)));
	e = wait_event(cmd, LIN_EVT_ERR, 100);
	zassert_not_null(e);
	zassert_equal(e->error_flags, LIN_ERR_BUS_COLLISION);
	zassert_false(saw_event(cmd, LIN_EVT_TX_DATA));
	k_msleep(15);
	zassert_ok(lin_send(cmd, &m, K_MSEC(100)), "not free after the collision");
}

ZTEST(lin_nxp_s32_lpuart, test_no_echo)
{
	struct lin_msg m = {.id = 0x14, .data_len = 1, .checksum_type = LIN_CHECKSUM_CLASSIC};
	const struct lin_event *e;

	lin_lpuart_emul_set_connected(CMD_BASE, false);
	zassert_ok(lin_send(cmd, &m, K_MSEC(100)));
	e = wait_event(cmd, LIN_EVT_ERR, 50);
	zassert_not_null(e, "a break that never came back");
	zassert_equal(e->error_flags, LIN_ERR_BUS_COLLISION);
	zassert_false(saw_event(rsp, LIN_EVT_RX_HEADER));
	lin_lpuart_emul_set_connected(CMD_BASE, true);
}

ZTEST(lin_nxp_s32_lpuart, test_busy)
{
	struct lin_msg m = {.id = 0x15, .data_len = 8, .checksum_type = LIN_CHECKSUM_CLASSIC};

	rsp_action = RSP_READ;
	rsp_msg.data_len = 8;
	zassert_ok(lin_send(cmd, &m, K_MSEC(100)));
	zassert_equal(lin_send(cmd, &m, K_MSEC(100)), -EBUSY);
	zassert_equal(lin_receive(cmd, &m, K_MSEC(100)), -EBUSY);
	zassert_equal(lin_wakeup_send(cmd), -EBUSY);
	zassert_not_null(wait_event(cmd, LIN_EVT_TX_DATA, 100));
}

ZTEST(lin_nxp_s32_lpuart, test_wakeup)
{
	zassert_ok(lin_wakeup_send(cmd));
	zassert_not_null(wait_event(cmd, LIN_EVT_TX_WAKEUP, 50));
	zassert_not_null(wait_event(rsp, LIN_EVT_RX_WAKEUP, 50));
}

ZTEST(lin_nxp_s32_lpuart, test_frame_time)
{
	struct lin_msg m = {.id = 0x16, .data_len = 8, .checksum_type = LIN_CHECKSUM_CLASSIC};
	/* break 13 + delimiter 1 + sync 10 + PID 10 + 9 bytes * 10 */
	const uint64_t nominal_us = (124ULL * BIT_NS) / NSEC_PER_USEC;
	uint64_t us;
	int64_t t0;

	rsp_action = RSP_READ;
	rsp_msg.data_len = 8;
	t0 = k_uptime_ticks();
	zassert_ok(lin_send(cmd, &m, K_MSEC(100)));
	zassert_not_null(wait_event(cmd, LIN_EVT_TX_DATA, 100));
	us = k_ticks_to_us_floor64(k_uptime_ticks() - t0);
	/* LIN allows 40 % more; the emulator adds nothing between bytes */
	zassert_between_inclusive(us, nominal_us - 100, nominal_us * 14 / 10, "%llu us", us);
}

ZTEST(lin_nxp_s32_lpuart, test_filter_two_ids)
{
	const struct lin_filter f = {.primary_pid = ref_pid(0x01), .secondary_pid = ref_pid(0x02),
				     .mask = 0xFF};
	struct lin_msg m = {.data_len = 0, .checksum_type = LIN_CHECKSUM_CLASSIC};
	uint8_t ids[] = {0x01, 0x03, 0x02, 0x04};
	int headers = 0;

	zassert_ok(lin_set_rx_filter(rsp, &f));
	for (size_t i = 0; i < ARRAY_SIZE(ids); i++) {
		m.id = ids[i];
		zassert_ok(lin_send(cmd, &m, K_MSEC(100)));
		zassert_not_null(wait_event(cmd, LIN_EVT_TX_HEADER, 50));
		k_msleep(3);
		atomic_clear(&evcount);
		for (size_t k = 0; k < ARRAY_SIZE(evlog); k++) {
			if (evlog[k].dev == rsp && evlog[k].evt.type == LIN_EVT_RX_HEADER) {
				headers++;
			}
		}
		memset(evlog, 0, sizeof(evlog));
	}
	zassert_equal(headers, 2);
}

ZTEST_SUITE(lin_nxp_s32_lpuart, NULL, NULL, before, after, NULL);
