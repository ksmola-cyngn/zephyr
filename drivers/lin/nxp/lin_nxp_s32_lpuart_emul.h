/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * Register-level LPUART emulator for native_sim, for the NXP LPUART LIN driver.
 *
 * Models what the driver uses: BAUD, STAT, CTRL, DATA (no FIFO), break characters with
 * STAT[BRK13], STAT[LBKFE]/[LBKDIF], CTRL[LOOPS], per-character framing errors, overrun, and
 * timing from the baud rate. All LPUARTs not in loopback share one LIN bus; characters that
 * overlap on it are ANDed (dominant zeros win), and every receiver, the sender's included,
 * gets the result.
 */

#ifndef ZEPHYR_DRIVERS_LIN_NXP_LIN_NXP_S32_LPUART_EMUL_H_
#define ZEPHYR_DRIVERS_LIN_NXP_LIN_NXP_S32_LPUART_EMUL_H_

#include <stdbool.h>
#include <stdint.h>

#include <zephyr/device.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * Register an LPUART at @p base. @p isr is called, from interrupt context, while one of its
 * enabled interrupt flags is set; NULL for a bare node driven through the registers (tests).
 */
int lin_lpuart_emul_attach(uintptr_t base, uint32_t clock_hz,
			   void (*isr)(const struct device *dev), const struct device *dev);

uint32_t lin_lpuart_emul_read(uintptr_t base, uint32_t reg);
void lin_lpuart_emul_write(uintptr_t base, uint32_t reg, uint32_t val);

/** Fault injection: AND @p mask into the next character @p base puts on the bus. */
void lin_lpuart_emul_corrupt_next_tx(uintptr_t base, uint8_t mask);

/** Fault injection: take @p base off the bus (it neither drives nor hears it). */
void lin_lpuart_emul_set_connected(uintptr_t base, bool connected);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_DRIVERS_LIN_NXP_LIN_NXP_S32_LPUART_EMUL_H_ */
