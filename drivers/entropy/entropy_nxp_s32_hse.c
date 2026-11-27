/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT nxp_s32_hse_rng

#include <string.h>

#include <zephyr/cache.h>
#include <zephyr/device.h>
#include <zephyr/drivers/entropy.h>
#include <zephyr/drivers/firmware/nxp_s32_hse/nxp_s32_hse.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#define HSE_SRV_ID_GET_RANDOM_NUM 0x00000300U
#define HSE_RANDOM_MAX_LEN        512U

#if defined(CONFIG_ENTROPY_NXP_S32_HSE_RNG_CLASS_DRG3)
#define HSE_RNG_CLASS 0U
#elif defined(CONFIG_ENTROPY_NXP_S32_HSE_RNG_CLASS_DRG4)
#define HSE_RNG_CLASS 1U
#else
#define HSE_RNG_CLASS 2U /* PTG.3 */
#endif

#define HSE_TIMEOUT_MS 1000U
#define HSE_RETRIES    100U

struct hse_get_random_srv {
	struct nxp_s32_hse_srv_hdr hdr;
	uint8_t rng_class;
	uint8_t reserved[3];
	uint32_t len;
	uint32_t addr;
};

struct entropy_hse_config {
	const struct device *hse;
};

struct entropy_hse_data {
	struct k_sem lock;
};

/* Written by the HSE past the D-cache: cache-line aligned and sized */
static uint8_t hse_buf[HSE_RANDOM_MAX_LEN] __aligned(32);

BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) <= 1, "one instance: shared buffer");

static int entropy_hse_fill(const struct device *dev, uint8_t *buf, uint16_t len, bool poll)
{
	const struct entropy_hse_config *cfg = dev->config;
	unsigned int retries = 0U;
	int ret = 0;

	while (len > 0U) {
		size_t chunk = MIN(len, HSE_RANDOM_MAX_LEN);
		struct hse_get_random_srv srv = {
			.hdr.srv_id = HSE_SRV_ID_GET_RANDOM_NUM,
			.rng_class = HSE_RNG_CLASS,
			.len = chunk,
			.addr = (uint32_t)(uintptr_t)hse_buf,
		};

		sys_cache_data_flush_and_invd_range(hse_buf, sizeof(hse_buf));
		if (poll) {
			ret = nxp_s32_hse_request_poll(cfg->hse, &srv, sizeof(srv), NULL,
						       HSE_TIMEOUT_MS * USEC_PER_MSEC);
		} else {
			ret = nxp_s32_hse_request(cfg->hse, &srv, sizeof(srv), NULL,
						  K_MSEC(HSE_TIMEOUT_MS));
		}
		if ((ret == -EAGAIN) && (++retries < HSE_RETRIES)) {
			/* HSE firmware or its RNG still starting up */
			if (poll) {
				k_busy_wait(USEC_PER_MSEC);
			} else {
				k_msleep(1);
			}
			continue;
		}
		if (ret != 0) {
			break;
		}
		sys_cache_data_invd_range(hse_buf, sizeof(hse_buf));

		memcpy(buf, hse_buf, chunk);
		buf += chunk;
		len -= chunk;
	}

	return ret;
}

static int entropy_hse_get_entropy(const struct device *dev, uint8_t *buf, uint16_t len)
{
	struct entropy_hse_data *data = dev->data;
	int ret;

	k_sem_take(&data->lock, K_FOREVER);
	ret = entropy_hse_fill(dev, buf, len, false);
	k_sem_give(&data->lock);

	return ret;
}

static int entropy_hse_get_entropy_isr(const struct device *dev, uint8_t *buf, uint16_t len,
				       uint32_t flags)
{
	struct entropy_hse_data *data = dev->data;
	int ret;

	if ((flags & ENTROPY_BUSYWAIT) == 0U) {
		return -ENOTSUP;
	}

	/* A thread may own the buffer; don't wait for it from an ISR */
	if (k_sem_take(&data->lock, K_NO_WAIT) != 0) {
		return -EBUSY;
	}
	ret = entropy_hse_fill(dev, buf, len, true);
	k_sem_give(&data->lock);

	return (ret == 0) ? len : ret;
}

static int entropy_hse_init(const struct device *dev)
{
	const struct entropy_hse_config *cfg = dev->config;
	struct entropy_hse_data *data = dev->data;

	k_sem_init(&data->lock, 1, 1);

	return device_is_ready(cfg->hse) ? 0 : -ENODEV;
}

static DEVICE_API(entropy, entropy_hse_api) = {
	.get_entropy = entropy_hse_get_entropy,
	.get_entropy_isr = entropy_hse_get_entropy_isr,
};

#define ENTROPY_HSE_INIT(n)                                                                    \
	static const struct entropy_hse_config entropy_hse_config_##n = {                      \
		.hse = DEVICE_DT_GET(DT_INST_PARENT(n)),                                       \
	};                                                                                     \
                                                                                               \
	static struct entropy_hse_data entropy_hse_data_##n;                                   \
                                                                                               \
	DEVICE_DT_INST_DEFINE(n, entropy_hse_init, NULL, &entropy_hse_data_##n,                \
			      &entropy_hse_config_##n, PRE_KERNEL_1,                           \
			      CONFIG_ENTROPY_INIT_PRIORITY, &entropy_hse_api);

DT_INST_FOREACH_STATUS_OKAY(ENTROPY_HSE_INIT)
