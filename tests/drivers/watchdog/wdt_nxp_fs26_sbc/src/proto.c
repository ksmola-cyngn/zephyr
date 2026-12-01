/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/*
 * FS26 arithmetic (drivers/watchdog/wdt_nxp_fs26_sbc_proto.h) against the data sheet's and
 * AN14492's worked examples, and the SPI CRC against an independent bitwise implementation.
 */

#include <zephyr/ztest.h>

#include "wdt_nxp_fs26_sbc_proto.h"

/* DS 22.11.4: token 0xE4F0 releases both outputs with 0xB0D8. */
ZTEST(fs26_proto, test_release_word_datasheet_example)
{
	zassert_equal(fs26_release_word(0xE4F0, FS26_RELEASE_FS0B_FS1B), 0xB0D8);
}

/* AN14492 flowchart: the default token 0x5AB2 gives 0xB2A5 for both, 0x72A5 for FS0B only. */
ZTEST(fs26_proto, test_release_word_default_token)
{
	zassert_equal(fs26_release_word(0x5AB2, FS26_RELEASE_FS0B_FS1B), 0xB2A5);
	zassert_equal(fs26_release_word(0x5AB2, FS26_RELEASE_FS0B), 0x72A5);
	zassert_equal(fs26_release_word(0x5AB2, FS26_RELEASE_FS1B) >> 13, FS26_RELEASE_FS1B);
}

/* The selector never leaks into bits 12:0, whatever the token. */
ZTEST(fs26_proto, test_release_word_selector_isolated)
{
	for (uint32_t t = 0; t <= 0xFFFF; t += 0x1111) {
		uint16_t a = fs26_release_word((uint16_t)t, FS26_RELEASE_FS0B);
		uint16_t b = fs26_release_word((uint16_t)t, FS26_RELEASE_FS0B_FS1B);

		zassert_equal(a & 0x1FFF, b & 0x1FFF, "token 0x%04x", t);
	}
}

/* Challenger answer for the default token, as Zephyr's driver computes it. */
ZTEST(fs26_proto, test_wd_answer)
{
	zassert_equal(fs26_wd_answer(0x5AB2), 0xA54D);
	zassert_equal(fs26_wd_answer(0x0000), (uint16_t)((~(uint32_t)2U) / 4U));
}

/* Bitwise CRC-8, polynomial 0x1D, seed 0xFF, MSB first, over bits 31:8. */
static uint8_t ref_crc(uint32_t frame)
{
	uint8_t crc = 0xFF;

	for (int byte = 3; byte >= 1; byte--) {
		crc ^= (uint8_t)(frame >> (8 * byte));
		for (int i = 0; i < 8; i++) {
			crc = (crc & 0x80U) ? (uint8_t)((crc << 1) ^ 0x1DU) : (uint8_t)(crc << 1);
		}
	}
	return crc;
}

ZTEST(fs26_proto, test_frame_crc)
{
	static const uint32_t frames[] = {0x00000000, 0xAE000000, 0x4E5AB200, 0xD7123400,
					  0xFFFFFF00};

	for (size_t i = 0; i < ARRAY_SIZE(frames); i++) {
		zassert_equal(fs26_frame_crc(frames[i]), ref_crc(frames[i]), "frame 0x%08x",
			      frames[i]);
	}
	/* The CRC byte itself is not covered. */
	zassert_equal(fs26_frame_crc(0x12345600), fs26_frame_crc(0x123456FF));
}

ZTEST_SUITE(fs26_proto, NULL, NULL, NULL, NULL, NULL);
