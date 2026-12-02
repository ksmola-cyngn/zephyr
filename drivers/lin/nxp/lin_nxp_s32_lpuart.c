/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * LIN on an NXP LPUART, interrupt driven, one byte at a time.
 *
 * The receiver sees everything on the bus, what this node sends included (the transceiver
 * echoes it, or CTRL[LOOPS]), and the frame is sequenced off that echo: the header's break by
 * STAT[LBKDIF] and STAT[TC], every later byte by its echo arriving. So the node notices a
 * collision on the byte it lost, and a commander needs no responder to time its header.
 *
 * STAT[LBKFE] reports a LIN break (11 bit times dominant) without blocking the receiver; the
 * break itself also arrives as a 0x00 character with a framing error, which is skipped.
 */

#define DT_DRV_COMPAT nxp_s32_lpuart_lin

#include <zephyr/device.h>
#include <zephyr/drivers/clock_control.h>
#include <zephyr/drivers/lin.h>
#include <zephyr/drivers/lin/transceiver.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/spinlock.h>
#include <zephyr/sys/util.h>

#if defined(CONFIG_PINCTRL)
#include <zephyr/drivers/pinctrl.h>
#endif

#if defined(CONFIG_LIN_NXP_S32_LPUART_EMUL)
#include "lin_nxp_s32_lpuart_emul.h"
#else
#include <zephyr/sys/sys_io.h>
#endif

LOG_MODULE_REGISTER(lin_nxp_s32_lpuart, CONFIG_LIN_LOG_LEVEL);

/* LPUART registers and fields (S32K3xx RM, LPUART chapter). */
#define LPUART_GLOBAL 0x08U
#define LPUART_BAUD   0x10U
#define LPUART_STAT   0x14U
#define LPUART_CTRL   0x18U
#define LPUART_DATA   0x1CU

#define GLOBAL_RST BIT(1)

#define BAUD_SBR_MASK  GENMASK(12, 0)
#define BAUD_LBKDIE    BIT(15)
#define BAUD_BOTHEDGE  BIT(17)
#define BAUD_OSR_MASK  GENMASK(28, 24)

#define STAT_LBKFE   BIT(0)
#define STAT_MA2F    BIT(14)
#define STAT_MA1F    BIT(15)
#define STAT_PF      BIT(16)
#define STAT_FE      BIT(17)
#define STAT_NF      BIT(18)
#define STAT_OR      BIT(19)
#define STAT_IDLE    BIT(20)
#define STAT_RDRF    BIT(21)
#define STAT_TC      BIT(22)
#define STAT_TDRE    BIT(23)
#define STAT_BRK13   BIT(26)
#define STAT_RXEDGIF BIT(30)
#define STAT_LBKDIF  BIT(31)
/* Flags cleared by writing 1; everything else in STAT is configuration or read-only. */
#define STAT_W1C                                                                                   \
	(STAT_LBKDIF | STAT_RXEDGIF | STAT_IDLE | STAT_OR | STAT_NF | STAT_FE | STAT_PF |          \
	 STAT_MA1F | STAT_MA2F)

#define CTRL_LOOPS BIT(7)
#define CTRL_RE    BIT(18)
#define CTRL_TE    BIT(19)
#define CTRL_RIE   BIT(21)
#define CTRL_TCIE  BIT(22)
#define CTRL_ORIE  BIT(27)

#define DATA_BYTE   GENMASK(7, 0)
#define DATA_RXEMPT BIT(12)
#define DATA_FRETSC BIT(13) /* write: send a break (with zero data); read: framing error */
#define DATA_NOISY  BIT(15)

#define LIN_SYNC_BYTE   0x55U
#define LIN_WAKEUP_BYTE 0x80U /* start bit and 7 zeros: 8 dominant bits, 416 us at 19200 */
#define LIN_MAX_BITRATE 20000U
#define LIN_MIN_BITRATE 1000U

enum lin_lpuart_state {
	ST_IDLE,       /* between frames */
	ST_HDR_BREAK,  /* commander: break on the bus */
	ST_SYNC,       /* sync byte next */
	ST_PID,        /* protected identifier next */
	ST_HDR_RX,     /* responder: header accepted, waiting for lin_read()/lin_response() */
	ST_DATA_RX,    /* response bytes and checksum coming in */
	ST_DATA_TX,    /* this node sending the response, checking each echo */
};

enum lin_lpuart_op {
	OP_NONE,
	OP_SEND,     /* commander: header, then its own data */
	OP_RECEIVE,  /* commander: header, then a responder's data */
	OP_RESPONSE, /* responder: data for the header */
	OP_READ,     /* responder: the commander's data for the header */
	OP_WAKEUP,
};

struct lin_lpuart_config {
	struct lin_driver_config common; /* first: lin_get_transceiver() */
	uintptr_t base;
	const struct device *clock_dev;
	clock_control_subsys_t clock_subsys;
#if defined(CONFIG_PINCTRL)
	const struct pinctrl_dev_config *pincfg;
#endif
	void (*irq_config)(const struct device *dev);
	bool commander;
	bool conflict_detection;
	uint8_t break_len;
	uint8_t break_delimiter_len;
	bool loopback;
};

struct lin_lpuart_data {
	struct lin_driver_data common; /* first */
	const struct device *dev;
	struct k_spinlock lock;
	struct k_work_delayable timeout_work;
	uint32_t clock_hz;
	uint32_t bit_ns;

	struct lin_filter filter;
	bool filter_set;

	enum lin_lpuart_state state;
	enum lin_lpuart_op op;
	uint32_t generation; /* bumped when a frame ends: a late timeout is stale */
	bool break_seen;
	uint8_t pid;
	enum lin_checksum_type checksum_type;
	uint8_t len;               /* data bytes, without the checksum */
	uint8_t idx;               /* bytes seen on the bus after the PID */
	uint8_t buf[LIN_MAX_DLEN + 1]; /* data and checksum */
	struct lin_msg *rx_msg;
};

/* Events are collected under the lock and delivered after it, so a callback can call in. */
struct lin_lpuart_events {
	struct lin_event evt[3];
	uint8_t n;
};

static inline uint32_t lpuart_read(const struct lin_lpuart_config *cfg, uint32_t reg)
{
#if defined(CONFIG_LIN_NXP_S32_LPUART_EMUL)
	return lin_lpuart_emul_read(cfg->base, reg);
#else
	return sys_read32(cfg->base + reg);
#endif
}

static inline void lpuart_write(const struct lin_lpuart_config *cfg, uint32_t reg, uint32_t val)
{
#if defined(CONFIG_LIN_NXP_S32_LPUART_EMUL)
	lin_lpuart_emul_write(cfg->base, reg, val);
#else
	sys_write32(val, cfg->base + reg);
#endif
}

static inline void lpuart_ctrl_update(const struct lin_lpuart_config *cfg, uint32_t clear,
				      uint32_t set)
{
	lpuart_write(cfg, LPUART_CTRL, (lpuart_read(cfg, LPUART_CTRL) & ~clear) | set);
}

static uint8_t lin_checksum(enum lin_checksum_type type, uint8_t pid, const uint8_t *data,
			    uint8_t len)
{
	uint16_t sum = (type == LIN_CHECKSUM_ENHANCED) ? pid : 0U;

	for (uint8_t i = 0; i < len; i++) {
		sum += data[i];
		if (sum > 0xFFU) {
			sum -= 0xFFU;
		}
	}

	return (uint8_t)~sum;
}

/* LIN 2.x: a frame may take 40 % longer than its nominal 34 + 10 * (N + 1) bits. */
static k_timeout_t lin_frame_max_time(const struct lin_lpuart_data *data, uint8_t len)
{
	uint64_t bits = (14U * (34U + 10U * (len + 1U))) / 10U;

	return K_USEC(DIV_ROUND_UP(bits * data->bit_ns, NSEC_PER_USEC) + 1000U);
}

static void lin_add_event(struct lin_lpuart_events *evts, const struct lin_event *evt)
{
	if (evts->n < ARRAY_SIZE(evts->evt)) {
		evts->evt[evts->n++] = *evt;
	}
}

static void lin_dispatch(const struct device *dev, struct lin_lpuart_events *evts)
{
	struct lin_lpuart_data *data = dev->data;
	lin_event_callback_t cb = data->common.callback;

	for (uint8_t i = 0; i < evts->n; i++) {
		if (cb != NULL) {
			cb(dev, &evts->evt[i], data->common.callback_data);
		}
	}
	evts->n = 0;
}

/* Frame over, for whatever reason: back to waiting for a break. */
static void lin_end_frame(struct lin_lpuart_data *data)
{
	data->state = ST_IDLE;
	data->op = OP_NONE;
	data->rx_msg = NULL;
	data->idx = 0;
	data->generation++;
	(void)k_work_cancel_delayable(&data->timeout_work);
}

static void lin_error(struct lin_lpuart_data *data, struct lin_lpuart_events *evts,
		      lin_error_flags_t flags)
{
	struct lin_event evt = {.type = LIN_EVT_ERR, .status = -EIO, .error_flags = flags};

	/* Only worth reporting when this node took part in the frame. */
	if (data->op != OP_NONE || data->state == ST_HDR_RX) {
		lin_add_event(evts, &evt);
	}
	lin_end_frame(data);
}

static void lin_arm_timeout(struct lin_lpuart_data *data, k_timeout_t timeout)
{
	if (K_TIMEOUT_EQ(timeout, K_FOREVER)) {
		/* Never longer than the slowest frame: a missing responder must not wedge us. */
		timeout = lin_frame_max_time(data, LIN_MAX_DLEN);
	}
	if (!K_TIMEOUT_EQ(timeout, K_NO_WAIT)) {
		(void)k_work_reschedule(&data->timeout_work, timeout);
	}
}

static void lin_rx_complete(struct lin_lpuart_data *data, struct lin_lpuart_events *evts)
{
	uint8_t expect = lin_checksum(data->checksum_type, data->pid, data->buf, data->len);
	struct lin_event evt = {
		.type = LIN_EVT_RX_DATA,
		.data = {.pid = data->pid, .bytes_received = data->len,
			 .checksum = data->buf[data->len]},
	};

	if (data->buf[data->len] != expect) {
		lin_error(data, evts, LIN_ERR_INVALID_CHECKSUM);
		return;
	}

	if (data->rx_msg != NULL) {
		memcpy(data->rx_msg->data, data->buf, data->len);
	}
	lin_add_event(evts, &evt);
	lin_end_frame(data);
}

/* Start sending buf[0 .. len] (data and checksum); the rest follows each echo. */
static void lin_start_data_tx(const struct device *dev)
{
	const struct lin_lpuart_config *cfg = dev->config;
	struct lin_lpuart_data *data = dev->data;

	data->state = ST_DATA_TX;
	data->idx = 0;
	lpuart_write(cfg, LPUART_DATA, data->buf[0]);
}

static bool lin_filter_accepts(const struct lin_lpuart_data *data, uint8_t pid)
{
	const struct lin_filter *f = &data->filter;

	if (!data->filter_set || f->mask == 0U) {
		return true;
	}
	if ((pid & f->mask) == (f->primary_pid & f->mask)) {
		return true;
	}
	return (f->secondary_pid != 0U) && ((pid & f->mask) == (f->secondary_pid & f->mask));
}

static void lin_on_break(const struct device *dev, struct lin_lpuart_events *evts)
{
	struct lin_lpuart_data *data = dev->data;

	if (data->state == ST_HDR_BREAK) {
		data->break_seen = true; /* our own; the sync byte goes out once the break ends */
		return;
	}

	if (data->common.config.mode == LIN_MODE_COMMANDER) {
		/* A second commander, or a responder gone wrong. */
		if (data->op != OP_NONE && data->op != OP_WAKEUP) {
			lin_error(data, evts, LIN_ERR_BUS_COLLISION);
		}
		return;
	}

	if (data->state != ST_IDLE) {
		/* The commander gave up on the frame and started the next one. */
		lin_error(data, evts, LIN_ERR_FRAMING);
	}
	data->state = ST_SYNC;
}

static void lin_on_byte(const struct device *dev, uint32_t raw, struct lin_lpuart_events *evts)
{
	const struct lin_lpuart_config *cfg = dev->config;
	struct lin_lpuart_data *data = dev->data;
	const bool commander = (data->common.config.mode == LIN_MODE_COMMANDER);
	const bool check_echo = (data->common.config.flags & LIN_BUS_CONFLICT_DETECTION) != 0U;
	uint8_t val = FIELD_GET(DATA_BYTE, raw);
	struct lin_event evt = {0};

	if ((raw & DATA_FRETSC) != 0U) {
		if (val == 0U && (data->state == ST_IDLE || data->state == ST_HDR_BREAK ||
				  data->state == ST_SYNC)) {
			return; /* the break itself, which LBKDIF reports */
		}
		if (data->state != ST_IDLE) {
			lin_error(data, evts, LIN_ERR_FRAMING);
		}
		return;
	}

	switch (data->state) {
	case ST_IDLE:
		if (data->op == OP_WAKEUP && val == LIN_WAKEUP_BYTE) {
			evt.type = LIN_EVT_TX_WAKEUP;
			lin_add_event(evts, &evt);
			lin_end_frame(data);
		} else if (!commander && data->op == OP_NONE &&
			   (val == LIN_WAKEUP_BYTE || val == 0U)) {
			evt.type = LIN_EVT_RX_WAKEUP;
			lin_add_event(evts, &evt);
		}
		break;

	case ST_HDR_BREAK:
		/* Something on the bus before our break ended: not ours. */
		lin_error(data, evts, LIN_ERR_BUS_COLLISION);
		break;

	case ST_SYNC:
		if (val != LIN_SYNC_BYTE) {
			if (commander) {
				lin_error(data, evts, LIN_ERR_BUS_COLLISION);
			} else {
				lin_end_frame(data); /* not a frame we can follow */
			}
			break;
		}
		data->state = ST_PID;
		if (commander) {
			lpuart_write(cfg, LPUART_DATA, data->pid);
		}
		break;

	case ST_PID:
		if (commander) {
			if (val != data->pid) {
				lin_error(data, evts, LIN_ERR_BUS_COLLISION);
				break;
			}
			evt.type = LIN_EVT_TX_HEADER;
			evt.header.pid = val;
			lin_add_event(evts, &evt);
			if (data->op == OP_SEND && data->len > 0U) {
				lin_start_data_tx(dev);
			} else if (data->op == OP_RECEIVE) {
				data->state = ST_DATA_RX;
				data->idx = 0;
			} else {
				lin_end_frame(data); /* header only */
			}
			break;
		}
		if (!lin_verify_pid(val)) {
			evt.type = LIN_EVT_ERR;
			evt.status = -EIO;
			evt.error_flags = LIN_ERR_PARITY;
			lin_add_event(evts, &evt);
			lin_end_frame(data);
			break;
		}
		if (!lin_filter_accepts(data, val)) {
			lin_end_frame(data);
			break;
		}
		data->pid = val;
		data->state = ST_HDR_RX;
		data->idx = 0;
		lin_arm_timeout(data, K_FOREVER);
		evt.type = LIN_EVT_RX_HEADER;
		evt.header.pid = val;
		lin_add_event(evts, &evt);
		break;

	case ST_HDR_RX:
		/* The commander's data, before lin_read() asked for it. */
		if (data->idx < sizeof(data->buf)) {
			data->buf[data->idx++] = val;
		}
		break;

	case ST_DATA_RX:
		data->buf[data->idx++] = val;
		if (data->idx == data->len + 1U) {
			lin_rx_complete(data, evts);
		}
		break;

	case ST_DATA_TX:
		if (check_echo && val != data->buf[data->idx]) {
			lin_error(data, evts, LIN_ERR_BUS_COLLISION);
			break;
		}
		data->idx++;
		if (data->idx < data->len + 1U) {
			lpuart_write(cfg, LPUART_DATA, data->buf[data->idx]);
			break;
		}
		evt.type = LIN_EVT_TX_DATA;
		evt.data.pid = data->pid;
		lin_add_event(evts, &evt);
		lin_end_frame(data);
		break;
	}
}

/* The break has left the transmitter: delimiter, then the sync byte. */
static void lin_on_tx_complete(const struct device *dev, struct lin_lpuart_events *evts)
{
	const struct lin_lpuart_config *cfg = dev->config;
	struct lin_lpuart_data *data = dev->data;
	uint32_t delimiter_bits = MAX(data->common.config.break_delimiter_len, 1U);

	lpuart_ctrl_update(cfg, CTRL_TCIE, 0U);
	if (data->state != ST_HDR_BREAK) {
		return;
	}
	if (!data->break_seen) {
		/* The break went out but never came back: no transceiver, or the bus held low. */
		lin_error(data, evts, LIN_ERR_BUS_COLLISION);
		return;
	}

	k_busy_wait(DIV_ROUND_UP(delimiter_bits * data->bit_ns, NSEC_PER_USEC));
	data->state = ST_SYNC;
	lpuart_write(cfg, LPUART_DATA, LIN_SYNC_BYTE);
}

static void lin_lpuart_isr(const struct device *dev)
{
	const struct lin_lpuart_config *cfg = dev->config;
	struct lin_lpuart_data *data = dev->data;
	struct lin_lpuart_events evts = {0};
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	uint32_t stat = lpuart_read(cfg, LPUART_STAT);

	if ((stat & STAT_LBKDIF) != 0U) {
		lpuart_write(cfg, LPUART_STAT, (stat & ~STAT_W1C) | STAT_LBKDIF);
		lin_on_break(dev, &evts);
	}

	for (uint32_t raw = lpuart_read(cfg, LPUART_DATA); (raw & DATA_RXEMPT) == 0U;
	     raw = lpuart_read(cfg, LPUART_DATA)) {
		lin_on_byte(dev, raw, &evts);
	}

	stat = lpuart_read(cfg, LPUART_STAT);
	if ((stat & STAT_OR) != 0U) {
		if (data->state != ST_IDLE) {
			lin_error(data, &evts, LIN_ERR_OVERRUN);
		}
	}
	/* Per-character errors came with the data; drop the sticky copies. */
	lpuart_write(cfg, LPUART_STAT,
		     (stat & ~STAT_W1C) | (stat & (STAT_OR | STAT_FE | STAT_NF | STAT_PF)));

	if ((stat & STAT_TC) != 0U && (lpuart_read(cfg, LPUART_CTRL) & CTRL_TCIE) != 0U) {
		lin_on_tx_complete(dev, &evts);
	}

	k_spin_unlock(&data->lock, key);
	lin_dispatch(dev, &evts);
}

static void lin_timeout_handler(struct k_work *work)
{
	struct k_work_delayable *dwork = k_work_delayable_from_work(work);
	struct lin_lpuart_data *data = CONTAINER_OF(dwork, struct lin_lpuart_data, timeout_work);
	const struct device *dev = data->dev;
	const struct lin_lpuart_config *cfg = dev->config;
	struct lin_lpuart_events evts = {0};
	k_spinlock_key_t key = k_spin_lock(&data->lock);
	struct lin_event evt = {.status = -EAGAIN};

	switch (data->op) {
	case OP_SEND:
	case OP_RESPONSE:
		evt.type = (data->state == ST_DATA_TX) ? LIN_EVT_TX_DATA : LIN_EVT_TX_HEADER;
		break;
	case OP_RECEIVE:
	case OP_READ:
		evt.type = LIN_EVT_RX_DATA;
		break;
	case OP_WAKEUP:
		evt.type = LIN_EVT_TX_WAKEUP;
		break;
	default:
		/* A responder whose header nobody answered: quietly wait for the next one. */
		if (data->state != ST_IDLE) {
			lin_end_frame(data);
		}
		k_spin_unlock(&data->lock, key);
		return;
	}

	evt.data.pid = data->pid;
	lpuart_ctrl_update(cfg, CTRL_TCIE, 0U);
	lin_add_event(&evts, &evt);
	lin_end_frame(data);
	k_spin_unlock(&data->lock, key);
	lin_dispatch(dev, &evts);
}

static int lin_msg_check(const struct lin_msg *msg)
{
	if (msg == NULL || (msg->id & ~LIN_ID_MASK) != 0U || msg->data_len > LIN_MAX_DLEN) {
		return -EINVAL;
	}
	if (msg->checksum_type != LIN_CHECKSUM_CLASSIC &&
	    msg->checksum_type != LIN_CHECKSUM_ENHANCED) {
		return -EINVAL;
	}
	return 0;
}

static int lin_baud_set(const struct device *dev, uint32_t baudrate)
{
	const struct lin_lpuart_config *cfg = dev->config;
	struct lin_lpuart_data *data = dev->data;
	uint32_t best_osr = 0U, best_sbr = 0U, best_err = UINT32_MAX;
	uint32_t baud;

	/* Oversampling 4x to 32x, the divider that comes closest. */
	for (uint32_t osr = 4U; osr <= 32U; osr++) {
		uint32_t sbr = DIV_ROUND_CLOSEST(data->clock_hz, baudrate * osr);
		uint32_t actual, err;

		if (sbr == 0U || sbr > BAUD_SBR_MASK) {
			continue;
		}
		actual = data->clock_hz / (sbr * osr);
		err = (actual > baudrate) ? actual - baudrate : baudrate - actual;
		if (err < best_err) {
			best_err = err;
			best_osr = osr;
			best_sbr = sbr;
		}
	}

	if (best_osr == 0U || best_err > baudrate / 50U) { /* within 2 % */
		return -ENOTSUP;
	}

	lpuart_write(cfg, LPUART_BAUD,
		     FIELD_PREP(BAUD_OSR_MASK, best_osr - 1U) |
			     FIELD_PREP(BAUD_SBR_MASK, best_sbr) |
			     ((best_osr < 8U) ? BAUD_BOTHEDGE : 0U) | BAUD_LBKDIE);

	baud = data->clock_hz / (best_sbr * best_osr);
	data->bit_ns = DIV_ROUND_UP(NSEC_PER_SEC, baud);
	return 0;
}

static int lin_lpuart_start(const struct device *dev)
{
	const struct lin_lpuart_config *cfg = dev->config;
	struct lin_lpuart_data *data = dev->data;
	const struct device *phy = lin_get_transceiver(dev);
	k_spinlock_key_t key;
	int ret;

	if (data->common.started) {
		return -EALREADY;
	}

	if (phy != NULL) {
		ret = lin_transceiver_enable(phy, 0);
		if (ret < 0) {
			return ret;
		}
	}

	key = k_spin_lock(&data->lock);

	lpuart_write(cfg, LPUART_GLOBAL, GLOBAL_RST);
	lpuart_write(cfg, LPUART_GLOBAL, 0U);
	ret = lin_baud_set(dev, data->common.config.baudrate);
	if (ret == 0) {
		/*
		 * Break length and break flag only change with TE and RE off, as here. A
		 * responder never sends a break; BRK13 costs it nothing.
		 */
		lpuart_write(cfg, LPUART_STAT, STAT_W1C | STAT_LBKFE | STAT_BRK13);
		lpuart_write(cfg, LPUART_CTRL,
			     (cfg->loopback ? CTRL_LOOPS : 0U) | CTRL_RIE | CTRL_ORIE);
		lpuart_ctrl_update(cfg, 0U, CTRL_TE | CTRL_RE);
		data->state = ST_IDLE;
		data->op = OP_NONE;
		data->common.started = true;
	}

	k_spin_unlock(&data->lock, key);

	if (ret != 0 && phy != NULL) {
		(void)lin_transceiver_disable(phy);
	}
	return ret;
}

static int lin_lpuart_stop(const struct device *dev)
{
	const struct lin_lpuart_config *cfg = dev->config;
	struct lin_lpuart_data *data = dev->data;
	const struct device *phy = lin_get_transceiver(dev);
	k_spinlock_key_t key;

	if (!data->common.started) {
		return -EALREADY;
	}

	key = k_spin_lock(&data->lock);
	lpuart_write(cfg, LPUART_CTRL, 0U);
	lin_end_frame(data);
	data->common.started = false;
	k_spin_unlock(&data->lock, key);

	return (phy != NULL) ? lin_transceiver_disable(phy) : 0;
}

static int lin_lpuart_configure(const struct device *dev, const struct lin_config *config)
{
	const struct lin_lpuart_config *cfg = dev->config;
	struct lin_lpuart_data *data = dev->data;
	struct lin_config c;

	if (config == NULL) {
		return -EINVAL;
	}
	if (data->common.started) {
		return -EBUSY;
	}

	c = *config;
	if (c.mode != LIN_MODE_COMMANDER && c.mode != LIN_MODE_RESPONDER) {
		return -EINVAL;
	}
	if (c.baudrate < cfg->common.min_bitrate || c.baudrate > cfg->common.max_bitrate) {
		return -ENOTSUP;
	}
	/* The LPUART sends a 13-bit break (STAT[BRK13]) and detects one from 11 bits on. */
	if (c.mode == LIN_MODE_COMMANDER) {
		if (c.break_len == 0U) {
			c.break_len = 13U;
		}
		if (c.break_len != 13U) {
			return -ENOTSUP;
		}
	}
	if (c.break_delimiter_len == 0U) {
		c.break_delimiter_len = 1U;
	}
	if (c.break_delimiter_len > 4U) {
		return -ENOTSUP;
	}
	/* LIN_BUS_AUTO_SYNC: the bit rate is fixed; the sync byte is checked, not measured. */

	data->common.config = c;
	data->filter_set = false;
	return 0;
}

static int lin_lpuart_get_config(const struct device *dev, struct lin_config *config)
{
	struct lin_lpuart_data *data = dev->data;

	if (config == NULL) {
		return -EINVAL;
	}
	*config = data->common.config;
	return 0;
}

static int lin_lpuart_set_rx_filter(const struct device *dev, const struct lin_filter *filter)
{
	struct lin_lpuart_data *data = dev->data;
	k_spinlock_key_t key;

	if (data->common.config.mode == LIN_MODE_COMMANDER) {
		return -EPERM;
	}

	key = k_spin_lock(&data->lock);
	if (filter == NULL) {
		data->filter_set = false;
	} else {
		data->filter = *filter;
		data->filter_set = true;
	}
	k_spin_unlock(&data->lock, key);
	return 0;
}

/* Commander: send a header, then op's data phase. */
static int lin_commander_frame(const struct device *dev, const struct lin_msg *msg,
			       k_timeout_t timeout, enum lin_lpuart_op op)
{
	const struct lin_lpuart_config *cfg = dev->config;
	struct lin_lpuart_data *data = dev->data;
	k_spinlock_key_t key;
	int ret = lin_msg_check(msg);

	if (ret != 0) {
		return ret;
	}
	if (data->common.config.mode != LIN_MODE_COMMANDER) {
		return -EPERM;
	}
	if (!data->common.started) {
		return -ENETDOWN;
	}

	key = k_spin_lock(&data->lock);
	if (data->op != OP_NONE || data->state != ST_IDLE) {
		k_spin_unlock(&data->lock, key);
		return -EBUSY;
	}

	data->op = op;
	data->pid = lin_compute_pid(msg->id);
	data->checksum_type = msg->checksum_type;
	data->len = msg->data_len;
	data->idx = 0;
	if (op == OP_SEND) {
		memcpy(data->buf, msg->data, msg->data_len);
		data->buf[msg->data_len] =
			lin_checksum(msg->checksum_type, data->pid, msg->data, msg->data_len);
	} else {
		data->rx_msg = (struct lin_msg *)msg;
	}

	data->state = ST_HDR_BREAK;
	data->break_seen = false;
	lpuart_write(cfg, LPUART_DATA, DATA_FRETSC); /* break */
	lpuart_ctrl_update(cfg, 0U, CTRL_TCIE);
	lin_arm_timeout(data, timeout);
	k_spin_unlock(&data->lock, key);
	return 0;
}

static int lin_lpuart_send(const struct device *dev, const struct lin_msg *msg,
			   k_timeout_t timeout)
{
	return lin_commander_frame(dev, msg, timeout, OP_SEND);
}

static int lin_lpuart_receive(const struct device *dev, struct lin_msg *msg, k_timeout_t timeout)
{
	return lin_commander_frame(dev, msg, timeout, OP_RECEIVE);
}

/* Responder: answer, or take in, the data of the header just received. */
static int lin_responder_data(const struct device *dev, const struct lin_msg *msg,
			      k_timeout_t timeout, enum lin_lpuart_op op)
{
	struct lin_lpuart_data *data = dev->data;
	struct lin_lpuart_events evts = {0};
	k_spinlock_key_t key;
	int ret = lin_msg_check(msg);

	if (ret != 0) {
		return ret;
	}
	if (data->common.config.mode != LIN_MODE_RESPONDER) {
		return -EPERM;
	}

	key = k_spin_lock(&data->lock);
	if (data->state != ST_HDR_RX || data->op != OP_NONE) {
		k_spin_unlock(&data->lock, key);
		return -EFAULT;
	}

	data->op = op;
	data->checksum_type = msg->checksum_type;
	data->len = msg->data_len;
	if (op == OP_RESPONSE) {
		memcpy(data->buf, msg->data, msg->data_len);
		data->buf[msg->data_len] =
			lin_checksum(msg->checksum_type, data->pid, msg->data, msg->data_len);
		lin_start_data_tx(dev);
	} else {
		data->rx_msg = (struct lin_msg *)msg;
		data->state = ST_DATA_RX;
		if (data->idx >= data->len + 1U) {
			lin_rx_complete(data, &evts); /* it all came in already */
		}
	}
	if (data->op != OP_NONE) {
		lin_arm_timeout(data, timeout);
	}
	k_spin_unlock(&data->lock, key);
	lin_dispatch(dev, &evts);
	return 0;
}

static int lin_lpuart_response(const struct device *dev, const struct lin_msg *msg,
			       k_timeout_t timeout)
{
	return lin_responder_data(dev, msg, timeout, OP_RESPONSE);
}

static int lin_lpuart_read(const struct device *dev, struct lin_msg *msg, k_timeout_t timeout)
{
	return lin_responder_data(dev, msg, timeout, OP_READ);
}

static int lin_lpuart_wakeup_send(const struct device *dev)
{
	const struct lin_lpuart_config *cfg = dev->config;
	struct lin_lpuart_data *data = dev->data;
	k_spinlock_key_t key;

	if (!data->common.started) {
		return -ENETDOWN;
	}

	key = k_spin_lock(&data->lock);
	if (data->op != OP_NONE || data->state != ST_IDLE) {
		k_spin_unlock(&data->lock, key);
		return -EBUSY;
	}
	data->op = OP_WAKEUP;
	lpuart_write(cfg, LPUART_DATA, LIN_WAKEUP_BYTE);
	lin_arm_timeout(data, K_FOREVER);
	k_spin_unlock(&data->lock, key);
	return 0;
}

static int lin_lpuart_set_event_callback(const struct device *dev, lin_event_callback_t callback,
					 void *user_data)
{
	struct lin_lpuart_data *data = dev->data;
	k_spinlock_key_t key = k_spin_lock(&data->lock);

	data->common.callback = callback;
	data->common.callback_data = user_data;
	k_spin_unlock(&data->lock, key);
	return 0;
}

static DEVICE_API(lin, lin_lpuart_api) = {
	.start = lin_lpuart_start,
	.stop = lin_lpuart_stop,
	.configure = lin_lpuart_configure,
	.get_config = lin_lpuart_get_config,
	.set_rx_filter = lin_lpuart_set_rx_filter,
	.send = lin_lpuart_send,
	.receive = lin_lpuart_receive,
	.response = lin_lpuart_response,
	.read = lin_lpuart_read,
	.wakeup_send = lin_lpuart_wakeup_send,
	.set_event_callback = lin_lpuart_set_event_callback,
};

static int lin_lpuart_init(const struct device *dev)
{
	const struct lin_lpuart_config *cfg = dev->config;
	struct lin_lpuart_data *data = dev->data;
	int ret;

	data->dev = dev;
	k_work_init_delayable(&data->timeout_work, lin_timeout_handler);

	if (!device_is_ready(cfg->clock_dev)) {
		return -ENODEV;
	}
	ret = clock_control_on(cfg->clock_dev, cfg->clock_subsys);
	if (ret != 0 && ret != -ENOSYS && ret != -EALREADY) {
		return ret;
	}
	ret = clock_control_get_rate(cfg->clock_dev, cfg->clock_subsys, &data->clock_hz);
	if (ret != 0) {
		return ret;
	}

#if defined(CONFIG_PINCTRL)
	if (cfg->pincfg != NULL && !cfg->loopback) {
		ret = pinctrl_apply_state(cfg->pincfg, PINCTRL_STATE_DEFAULT);
		if (ret != 0) {
			return ret;
		}
	}
#endif

	data->common.config = (struct lin_config){
		.mode = cfg->commander ? LIN_MODE_COMMANDER : LIN_MODE_RESPONDER,
		.baudrate = cfg->common.bitrate,
		.break_len = cfg->break_len,
		.break_delimiter_len = cfg->break_delimiter_len,
		.flags = cfg->conflict_detection ? LIN_BUS_CONFLICT_DETECTION : 0U,
	};

	cfg->irq_config(dev);
	return 0;
}

#if defined(CONFIG_LIN_NXP_S32_LPUART_EMUL)
#define LIN_LPUART_IRQ_CONFIG(n)                                                                   \
	static void lin_lpuart_irq_config_##n(const struct device *dev)                            \
	{                                                                                          \
		const struct lin_lpuart_config *cfg = dev->config;                                 \
		struct lin_lpuart_data *data = dev->data;                                          \
                                                                                                   \
		lin_lpuart_emul_attach(cfg->base, data->clock_hz, lin_lpuart_isr, dev);            \
	}
#else
#define LIN_LPUART_IRQ_CONFIG(n)                                                                   \
	static void lin_lpuart_irq_config_##n(const struct device *dev)                            \
	{                                                                                          \
		ARG_UNUSED(dev);                                                                   \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), lin_lpuart_isr,             \
			    DEVICE_DT_INST_GET(n), 0);                                             \
		irq_enable(DT_INST_IRQN(n));                                                       \
	}
#endif

#if defined(CONFIG_PINCTRL)
#define LIN_LPUART_PINCTRL_DEFINE(n)                                                               \
	IF_ENABLED(DT_INST_PINCTRL_HAS_IDX(n, 0), (PINCTRL_DT_INST_DEFINE(n);))
#define LIN_LPUART_PINCTRL_INIT(n)                                                                 \
	.pincfg = COND_CODE_1(DT_INST_PINCTRL_HAS_IDX(n, 0),                                       \
			      (PINCTRL_DT_INST_DEV_CONFIG_GET(n)), (NULL)),
#else
#define LIN_LPUART_PINCTRL_DEFINE(n)
#define LIN_LPUART_PINCTRL_INIT(n)
#endif

#define LIN_LPUART_INIT(n)                                                                         \
	LIN_LPUART_PINCTRL_DEFINE(n)                                                               \
	LIN_LPUART_IRQ_CONFIG(n)                                                                   \
                                                                                                   \
	static const struct lin_lpuart_config lin_lpuart_config_##n = {                            \
		.common = LIN_DT_DRIVER_CONFIG_INST_GET(n, LIN_MIN_BITRATE, LIN_MAX_BITRATE),      \
		.base = DT_INST_REG_ADDR(n),                                                       \
		.clock_dev = DEVICE_DT_GET(DT_INST_CLOCKS_CTLR(n)),                                \
		.clock_subsys = (clock_control_subsys_t)DT_INST_PHA_BY_IDX_OR(n, clocks, 0, name,  \
									      0),                  \
		LIN_LPUART_PINCTRL_INIT(n)                                                         \
		.irq_config = lin_lpuart_irq_config_##n,                                           \
		.commander = DT_INST_PROP(n, commander),                                           \
		.conflict_detection = DT_INST_PROP(n, conflict_detection),                         \
		.break_len = DT_INST_PROP(n, break_len),                                           \
		.break_delimiter_len = DT_INST_PROP(n, break_delimiter),                           \
		.loopback = DT_INST_PROP(n, loopback),                                             \
	};                                                                                         \
                                                                                                   \
	static struct lin_lpuart_data lin_lpuart_data_##n;                                         \
                                                                                                   \
	DEVICE_DT_INST_DEFINE(n, lin_lpuart_init, NULL, &lin_lpuart_data_##n,                      \
			      &lin_lpuart_config_##n, POST_KERNEL, CONFIG_LIN_INIT_PRIORITY,       \
			      &lin_lpuart_api);

DT_INST_FOREACH_STATUS_OKAY(LIN_LPUART_INIT)
