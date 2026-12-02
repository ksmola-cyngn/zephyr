/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* LPUART emulator for the NXP LPUART LIN driver on native_sim. See the header. */

#include <errno.h>

#include <zephyr/arch/posix/posix_soc_if.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#include "lin_nxp_s32_lpuart_emul.h"

#define EMUL_MAX_NODES 8
#define EMUL_IRQ       CONFIG_LIN_NXP_S32_LPUART_EMUL_IRQ

#define REG_GLOBAL 0x08U
#define REG_BAUD   0x10U
#define REG_STAT   0x14U
#define REG_CTRL   0x18U
#define REG_DATA   0x1CU

#define GLOBAL_RST BIT(1)

#define BAUD_SBR_MASK GENMASK(12, 0)
#define BAUD_LBKDIE   BIT(15)
#define BAUD_OSR_MASK GENMASK(28, 24)
#define BAUD_RESET    0x0F000004U

#define STAT_LBKFE  BIT(0)
#define STAT_MA2F   BIT(14)
#define STAT_MA1F   BIT(15)
#define STAT_PF     BIT(16)
#define STAT_FE     BIT(17)
#define STAT_NF     BIT(18)
#define STAT_OR     BIT(19)
#define STAT_IDLE   BIT(20)
#define STAT_RDRF   BIT(21)
#define STAT_TC     BIT(22)
#define STAT_TDRE   BIT(23)
#define STAT_RAF    BIT(24)
#define STAT_LBKDE  BIT(25)
#define STAT_BRK13  BIT(26)
#define STAT_RXEDGIF BIT(30)
#define STAT_LBKDIF BIT(31)
#define STAT_W1C                                                                                   \
	(STAT_LBKDIF | STAT_RXEDGIF | STAT_IDLE | STAT_OR | STAT_NF | STAT_FE | STAT_PF |          \
	 STAT_MA1F | STAT_MA2F)
#define STAT_RO (STAT_RDRF | STAT_TC | STAT_TDRE | STAT_RAF)

#define CTRL_LOOPS BIT(7)
#define CTRL_SBK   BIT(16)
#define CTRL_RE    BIT(18)
#define CTRL_TE    BIT(19)
#define CTRL_ILIE  BIT(20)
#define CTRL_RIE   BIT(21)
#define CTRL_TCIE  BIT(22)
#define CTRL_TIE   BIT(23)
#define CTRL_PEIE  BIT(24)
#define CTRL_FEIE  BIT(25)
#define CTRL_NEIE  BIT(26)
#define CTRL_ORIE  BIT(27)

#define DATA_R9T9   BIT(9)
#define DATA_LINBRK BIT(10)
#define DATA_RXEMPT BIT(12)
#define DATA_FRETSC BIT(13)

/* A character on a wire: 8 data bits, or a break of some length. */
#define CH_BREAK      BIT(15)
#define CH_BREAK_BITS GENMASK(14, 8)
#define CH_DATA       GENMASK(7, 0)

struct emul_wire;

struct emul_node {
	bool used;
	bool connected;
	uintptr_t base;
	uint32_t clock_hz;
	void (*isr)(const struct device *dev);
	const struct device *dev;

	uint32_t baud;
	uint32_t ctrl;
	uint32_t stat; /* configuration bits and the W1C flags */

	bool rx_full;
	uint32_t rx_data;
	bool linbrk_next;

	bool tx_busy;
	bool tx_queued;
	uint16_t tx_next;
	bool corrupt;
	uint8_t corrupt_mask;

	struct emul_wire *own; /* its loopback, or nowhere when disconnected */
};

struct emul_wire {
	struct k_timer timer;
	bool busy;
	uint16_t ch;
	uint32_t senders;          /* bitmap of node indices */
	struct emul_node *only;    /* NULL: the bus; else this node's own wire */
	bool deliver;              /* false: a disconnected node's wire */
};

static struct emul_node nodes[EMUL_MAX_NODES];
static struct emul_wire bus;
static struct emul_wire own_wires[EMUL_MAX_NODES];
static bool irq_ready;

static struct emul_node *node_get(uintptr_t base)
{
	for (int i = 0; i < EMUL_MAX_NODES; i++) {
		if (nodes[i].used && nodes[i].base == base) {
			return &nodes[i];
		}
	}
	return NULL;
}

static uint32_t node_stat(const struct emul_node *n)
{
	return n->stat | (n->rx_full ? STAT_RDRF : 0U) | (n->tx_queued ? 0U : STAT_TDRE) |
	       (n->tx_busy ? 0U : STAT_TC);
}

static bool node_irq_pending(const struct emul_node *n)
{
	uint32_t s = node_stat(n);
	uint32_t c = n->ctrl;

	return ((n->baud & BAUD_LBKDIE) && (s & STAT_LBKDIF)) ||
	       ((c & CTRL_RIE) && (s & STAT_RDRF)) || ((c & CTRL_TIE) && (s & STAT_TDRE)) ||
	       ((c & CTRL_TCIE) && (s & STAT_TC)) ||
	       ((c & CTRL_ORIE) && (s & STAT_OR)) || ((c & CTRL_FEIE) && (s & STAT_FE)) ||
	       ((c & CTRL_NEIE) && (s & STAT_NF)) || ((c & CTRL_PEIE) && (s & STAT_PF)) ||
	       ((c & CTRL_ILIE) && (s & STAT_IDLE));
}

static void irq_check(void)
{
	for (int i = 0; i < EMUL_MAX_NODES; i++) {
		if (nodes[i].used && nodes[i].isr != NULL && node_irq_pending(&nodes[i])) {
			posix_sw_set_pending_IRQ(EMUL_IRQ);
			return;
		}
	}
}

static void emul_dispatch(const void *arg)
{
	ARG_UNUSED(arg);

	for (int i = 0; i < EMUL_MAX_NODES; i++) {
		struct emul_node *n = &nodes[i];

		/* Level triggered, but bounded: a driver that never clears a flag shows up. */
		for (int k = 0; k < 16 && n->used && n->isr != NULL && node_irq_pending(n); k++) {
			n->isr(n->dev);
		}
	}
}

static uint64_t node_bit_ns(const struct emul_node *n)
{
	uint32_t sbr = MAX(FIELD_GET(BAUD_SBR_MASK, n->baud), 1U);
	uint32_t osr = FIELD_GET(BAUD_OSR_MASK, n->baud) + 1U;

	return ((uint64_t)NSEC_PER_SEC * sbr * osr) / n->clock_hz;
}

static uint32_t ch_bits(uint16_t ch)
{
	return (ch & CH_BREAK) ? FIELD_GET(CH_BREAK_BITS, ch) : 10U;
}

static void rx_put(struct emul_node *n, uint32_t val)
{
	if (n->rx_full) {
		n->stat |= STAT_OR;
		return;
	}
	n->rx_data = val;
	n->rx_full = true;
	if (val & DATA_FRETSC) {
		n->stat |= STAT_FE;
	}
}

static void deliver(struct emul_node *n, uint16_t ch)
{
	if (!(n->ctrl & CTRL_RE)) {
		return;
	}

	if (ch & CH_BREAK) {
		bool lin_break = ch_bits(ch) >= 11U;

		if (n->stat & STAT_LBKDE) {
			if (lin_break) {
				n->stat |= STAT_LBKDIF;
			}
			return;
		}
		/* Zeros where the stop bit should be: a 0x00 with a framing error. */
		rx_put(n, DATA_FRETSC);
		if (lin_break && (n->stat & STAT_LBKFE)) {
			n->stat |= STAT_LBKDIF;
			n->linbrk_next = true;
		}
		return;
	}

	if (n->stat & STAT_LBKDE) {
		return; /* only a LIN break gets through */
	}
	rx_put(n, (ch & CH_DATA) | (n->linbrk_next ? DATA_LINBRK : 0U));
	n->linbrk_next = false;
}

static void tx_start(struct emul_node *n, uint16_t ch);

static void wire_done(struct k_timer *timer)
{
	struct emul_wire *w = CONTAINER_OF(timer, struct emul_wire, timer);
	uint16_t ch = w->ch;
	uint32_t senders = w->senders;

	w->busy = false;
	w->senders = 0U;

	if (w->deliver) {
		for (int i = 0; i < EMUL_MAX_NODES; i++) {
			struct emul_node *n = &nodes[i];
			bool on_wire = (w->only != NULL) ? (n == w->only)
							 : (n->used && n->connected &&
							    !(n->ctrl & CTRL_LOOPS));

			if (on_wire) {
				deliver(n, ch);
			}
		}
	}

	for (int i = 0; i < EMUL_MAX_NODES; i++) {
		struct emul_node *n = &nodes[i];

		if (!(senders & BIT(i))) {
			continue;
		}
		if (n->tx_queued) {
			n->tx_queued = false;
			tx_start(n, n->tx_next);
		} else {
			n->tx_busy = false;
		}
	}

	irq_check();
}

static void tx_start(struct emul_node *n, uint16_t ch)
{
	struct emul_wire *w;
	int idx = n - nodes;

	if (n->corrupt && !(ch & CH_BREAK)) {
		ch &= (uint16_t)n->corrupt_mask;
		n->corrupt = false;
	}

	if (n->ctrl & CTRL_LOOPS) {
		w = n->own;
		w->only = n;
		w->deliver = true;
	} else if (!n->connected) {
		w = n->own;
		w->only = n;
		w->deliver = false;
	} else {
		w = &bus;
	}

	n->tx_busy = true;

	if (w->busy) {
		/* Overlapping senders: dominant bits win; a break stays a break. */
		if ((ch & CH_BREAK) || (w->ch & CH_BREAK)) {
			uint32_t bits = MAX((ch & CH_BREAK) ? ch_bits(ch) : 0U,
					    (w->ch & CH_BREAK) ? ch_bits(w->ch) : 0U);

			w->ch = CH_BREAK | FIELD_PREP(CH_BREAK_BITS, bits);
		} else {
			w->ch &= ch;
		}
		w->senders |= BIT(idx);
		return;
	}

	w->busy = true;
	w->ch = ch;
	w->senders = BIT(idx);
	k_timer_start(&w->timer, K_NSEC(ch_bits(ch) * node_bit_ns(n)), K_NO_WAIT);
}

static void tx_char(struct emul_node *n, uint16_t ch)
{
	if (!(n->ctrl & CTRL_TE)) {
		return;
	}
	if (!n->tx_busy) {
		tx_start(n, ch);
	} else if (!n->tx_queued) {
		n->tx_queued = true;
		n->tx_next = ch;
	}
	/* else: the real LPUART without a FIFO loses it as well */
}

static uint16_t break_ch(const struct emul_node *n)
{
	return CH_BREAK | FIELD_PREP(CH_BREAK_BITS, (n->stat & STAT_BRK13) ? 13U : 10U);
}

static void node_reset(struct emul_node *n)
{
	n->baud = BAUD_RESET;
	n->ctrl = 0U;
	n->stat = 0U;
	n->rx_full = false;
	n->linbrk_next = false;
	n->tx_busy = false;
	n->tx_queued = false;
	n->corrupt = false;
}

int lin_lpuart_emul_attach(uintptr_t base, uint32_t clock_hz,
			   void (*isr)(const struct device *dev), const struct device *dev)
{
	unsigned int key = irq_lock();
	struct emul_node *n = node_get(base);
	int ret = 0;

	if (!irq_ready) {
		IRQ_CONNECT(EMUL_IRQ, 1, emul_dispatch, NULL, 0);
		irq_enable(EMUL_IRQ);
		k_timer_init(&bus.timer, wire_done, NULL);
		bus.deliver = true;
		for (int i = 0; i < EMUL_MAX_NODES; i++) {
			k_timer_init(&own_wires[i].timer, wire_done, NULL);
		}
		irq_ready = true;
	}

	for (int i = 0; n == NULL && i < EMUL_MAX_NODES; i++) {
		if (!nodes[i].used) {
			n = &nodes[i];
			n->used = true;
			n->own = &own_wires[i];
		}
	}

	if (n == NULL) {
		ret = -ENOMEM;
	} else {
		n->base = base;
		n->clock_hz = clock_hz;
		n->isr = isr;
		n->dev = dev;
		n->connected = true;
		node_reset(n);
	}

	irq_unlock(key);
	return ret;
}

uint32_t lin_lpuart_emul_read(uintptr_t base, uint32_t reg)
{
	unsigned int key = irq_lock();
	struct emul_node *n = node_get(base);
	uint32_t val = 0U;

	if (n != NULL) {
		switch (reg) {
		case REG_BAUD:
			val = n->baud;
			break;
		case REG_STAT:
			val = node_stat(n);
			break;
		case REG_CTRL:
			val = n->ctrl;
			break;
		case REG_DATA:
			if (n->rx_full) {
				val = n->rx_data;
				n->rx_full = false;
			} else {
				val = DATA_RXEMPT;
			}
			break;
		default:
			break;
		}
	}

	irq_unlock(key);
	return val;
}

void lin_lpuart_emul_write(uintptr_t base, uint32_t reg, uint32_t val)
{
	unsigned int key = irq_lock();
	struct emul_node *n = node_get(base);

	if (n == NULL) {
		irq_unlock(key);
		return;
	}

	switch (reg) {
	case REG_GLOBAL:
		if (val & GLOBAL_RST) {
			node_reset(n);
		}
		break;
	case REG_BAUD:
		n->baud = val;
		break;
	case REG_STAT:
		n->stat = (n->stat & STAT_W1C & ~val) | (val & ~(STAT_W1C | STAT_RO));
		break;
	case REG_CTRL: {
		bool sbk_rise = (val & CTRL_SBK) && !(n->ctrl & CTRL_SBK);

		n->ctrl = val;
		if (sbk_rise) {
			tx_char(n, break_ch(n));
		}
		break;
	}
	case REG_DATA:
		if (val & DATA_FRETSC) {
			if ((val & (CH_DATA | DATA_R9T9)) == 0U) {
				tx_char(n, break_ch(n));
			}
			/* an idle character: nothing to model */
		} else {
			tx_char(n, val & CH_DATA);
		}
		break;
	default:
		break;
	}

	irq_check();
	irq_unlock(key);
}

void lin_lpuart_emul_corrupt_next_tx(uintptr_t base, uint8_t mask)
{
	unsigned int key = irq_lock();
	struct emul_node *n = node_get(base);

	if (n != NULL) {
		n->corrupt = true;
		n->corrupt_mask = mask;
	}
	irq_unlock(key);
}

void lin_lpuart_emul_set_connected(uintptr_t base, bool connected)
{
	unsigned int key = irq_lock();
	struct emul_node *n = node_get(base);

	if (n != NULL) {
		n->connected = connected;
	}
	irq_unlock(key);
}
