/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file wdt_nxp_fs26_sbc_proto.h
 * @brief FS26 arithmetic with no hardware behind it: SPI frame CRC, challenger watchdog
 *        answer, FS0B/FS1B release word. Separate so the unit tests can check them against
 *        the data sheet's worked examples (tests/drivers/watchdog/wdt_nxp_fs26_sbc).
 */
#ifndef ZEPHYR_DRIVERS_WATCHDOG_WDT_NXP_FS26_SBC_PROTO_H_
#define ZEPHYR_DRIVERS_WATCHDOG_WDT_NXP_FS26_SBC_PROTO_H_

#include <stdint.h>
#include <zephyr/sys/crc.h>

/** CRC-8 of an SPI frame: polynomial 0x1D, seed 0xFF, over bits 31:8, MSB first (DS 15.8.1). */
static inline uint8_t fs26_frame_crc(uint32_t frame)
{
	uint8_t b[3] = {(uint8_t)(frame >> 24), (uint8_t)(frame >> 16), (uint8_t)(frame >> 8)};

	return crc8(b, sizeof(b), 0x1D, 0xFF, false);
}

/** Challenger watchdog answer to @p token (DS 22.6.1; as Zephyr's driver computes it). */
static inline uint16_t fs26_wd_answer(uint16_t token)
{
	uint32_t t = token;

	t *= 4U;
	t += 6U;
	t -= 4U;
	t = ~t;
	t /= 4U;
	return (uint16_t)t;
}

#define FS26_RELEASE_FS0B      0x3U /* FS_RELEASE_FS0B_FS1B[15:13] */
#define FS26_RELEASE_FS1B      0x6U
#define FS26_RELEASE_FS0B_FS1B 0x5U

/**
 * FS_RELEASE_FS0B_FS1B word from the current watchdog token (DS 22.11.4): the token
 * bit-reversed (bit 15 <-> bit 0) and inverted, bits 12:0, under the selector in 15:13.
 */
static inline uint16_t fs26_release_word(uint16_t token, uint16_t sel)
{
	uint16_t r = 0;

	for (int i = 0; i < 16; i++) {
		r |= (uint16_t)(((token >> (15 - i)) & 1U) << i);
	}
	return (uint16_t)((sel << 13) | (~r & 0x1FFFU));
}

#endif /* ZEPHYR_DRIVERS_WATCHDOG_WDT_NXP_FS26_SBC_PROTO_H_ */
