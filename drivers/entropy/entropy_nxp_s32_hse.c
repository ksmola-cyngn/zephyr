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
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(entropy_nxp_s32_hse, CONFIG_ENTROPY_LOG_LEVEL);

/* Messaging unit, host side (MUB) */
#define MU_FSR        0x104U
#define MU_TSR        0x124U
#define MU_RCR        0x128U
#define MU_RSR        0x12CU
#define MU_TR(ch)     (0x200U + 4U * (ch))
#define MU_RR(ch)     (0x280U + 4U * (ch))

/* HSE status, upper half of MU_FSR */
#define HSE_STATUS_INIT_OK     BIT(16 + 8)

/* Get Random Number service */
#define HSE_SRV_ID_GET_RANDOM_NUM        0x00000300U
#define HSE_SRV_RSP_OK                   0x55A5AA33U
#define HSE_SRV_RSP_RNG_INIT_IN_PROGRESS 0x33D7D92AU
#define HSE_RANDOM_MAX_LEN               512U

#if defined(CONFIG_ENTROPY_NXP_S32_HSE_RNG_CLASS_DRG3)
#define HSE_RNG_CLASS 0U
#elif defined(CONFIG_ENTROPY_NXP_S32_HSE_RNG_CLASS_DRG4)
#define HSE_RNG_CLASS 1U
#else
#define HSE_RNG_CLASS 2U /* PTG.3 */
#endif

/* Channel 0 is for HSE administration services */
#define HSE_CHANNEL 1U

#define HSE_TIMEOUT_MS 1000U
#define HSE_RETRIES    100U

/* Service descriptor: service ID, metadata, then the Get Random Number request */
struct hse_srv_desc {
	uint32_t srv_id;
	uint32_t meta;
	uint8_t rng_class;
	uint8_t reserved[3];
	uint32_t len;
	uint32_t addr;
};

struct entropy_hse_config {
	mem_addr_t base;
	void (*irq_config)(void);
};

struct entropy_hse_data {
	struct k_sem lock;
	struct k_sem done;
};

/*
 * The HSE reads the descriptor and writes the output through the system bus, past the
 * D-cache. Both are cache-line aligned and sized so cache maintenance touches nothing else.
 */
static struct hse_srv_desc hse_desc __aligned(32);
static uint8_t hse_buf[HSE_RANDOM_MAX_LEN] __aligned(32);

static bool entropy_hse_ready(mem_addr_t base)
{
	return (sys_read32(base + MU_FSR) & HSE_STATUS_INIT_OK) != 0U;
}

static bool entropy_hse_channel_free(mem_addr_t base)
{
	return ((sys_read32(base + MU_FSR) & BIT(HSE_CHANNEL)) == 0U) &&
	       ((sys_read32(base + MU_TSR) & BIT(HSE_CHANNEL)) != 0U) &&
	       ((sys_read32(base + MU_RSR) & BIT(HSE_CHANNEL)) == 0U);
}

static void entropy_hse_send(mem_addr_t base, size_t len)
{
	hse_desc.srv_id = HSE_SRV_ID_GET_RANDOM_NUM;
	hse_desc.meta = 0U;
	hse_desc.rng_class = HSE_RNG_CLASS;
	hse_desc.len = len;
	hse_desc.addr = (uint32_t)(uintptr_t)hse_buf;

	sys_cache_data_flush_range(&hse_desc, sizeof(hse_desc));
	sys_cache_data_flush_and_invd_range(hse_buf, sizeof(hse_buf));

	sys_write32((uint32_t)(uintptr_t)&hse_desc, base + MU_TR(HSE_CHANNEL));
}

static int entropy_hse_check(uint32_t rsp)
{
	if (rsp == HSE_SRV_RSP_OK) {
		return 0;
	}
	if (rsp == HSE_SRV_RSP_RNG_INIT_IN_PROGRESS) {
		return -EAGAIN;
	}
	LOG_ERR("HSE response 0x%08x", rsp);
	return -EIO;
}

/* One request, waiting for the receive interrupt */
static int entropy_hse_request(const struct device *dev, size_t len)
{
	const struct entropy_hse_config *cfg = dev->config;
	struct entropy_hse_data *data = dev->data;
	uint32_t rsp;

	if (!entropy_hse_ready(cfg->base)) {
		return -EAGAIN;
	}
	if (!entropy_hse_channel_free(cfg->base)) {
		return -EBUSY;
	}

	k_sem_reset(&data->done);
	entropy_hse_send(cfg->base, len);
	sys_set_bit(cfg->base + MU_RCR, HSE_CHANNEL);

	if (k_sem_take(&data->done, K_MSEC(HSE_TIMEOUT_MS)) != 0) {
		sys_clear_bit(cfg->base + MU_RCR, HSE_CHANNEL);
		LOG_ERR("HSE timeout");
		return -ETIMEDOUT;
	}

	rsp = sys_read32(cfg->base + MU_RR(HSE_CHANNEL));
	sys_cache_data_invd_range(hse_buf, sizeof(hse_buf));

	return entropy_hse_check(rsp);
}

/* One request, polling */
static int entropy_hse_request_poll(const struct device *dev, size_t len)
{
	const struct entropy_hse_config *cfg = dev->config;
	uint32_t rsp;

	if (!entropy_hse_ready(cfg->base)) {
		return -EAGAIN;
	}
	if (!entropy_hse_channel_free(cfg->base)) {
		return -EBUSY;
	}

	entropy_hse_send(cfg->base, len);

	if (!WAIT_FOR((sys_read32(cfg->base + MU_RSR) & BIT(HSE_CHANNEL)) != 0U,
		      HSE_TIMEOUT_MS * USEC_PER_MSEC, NULL)) {
		return -ETIMEDOUT;
	}

	rsp = sys_read32(cfg->base + MU_RR(HSE_CHANNEL));
	sys_cache_data_invd_range(hse_buf, sizeof(hse_buf));

	return entropy_hse_check(rsp);
}

static int entropy_hse_get_entropy(const struct device *dev, uint8_t *buf, uint16_t len)
{
	struct entropy_hse_data *data = dev->data;
	unsigned int retries = 0U;
	int ret = 0;

	k_sem_take(&data->lock, K_FOREVER);

	while (len > 0U) {
		size_t chunk = MIN(len, HSE_RANDOM_MAX_LEN);

		ret = entropy_hse_request(dev, chunk);
		if ((ret == -EAGAIN) && (++retries < HSE_RETRIES)) {
			/* HSE or its RNG still starting up */
			k_msleep(1);
			continue;
		}
		if (ret != 0) {
			break;
		}

		memcpy(buf, hse_buf, chunk);
		buf += chunk;
		len -= chunk;
	}

	k_sem_give(&data->lock);

	return ret;
}

static int entropy_hse_get_entropy_isr(const struct device *dev, uint8_t *buf, uint16_t len,
				       uint32_t flags)
{
	struct entropy_hse_data *data = dev->data;
	uint16_t total = len;
	unsigned int retries = 0U;
	int ret = 0;

	if ((flags & ENTROPY_BUSYWAIT) == 0U) {
		return -ENOTSUP;
	}

	/* A thread may own the channel; don't wait for it from an ISR */
	if (k_sem_take(&data->lock, K_NO_WAIT) != 0) {
		return -EBUSY;
	}

	while (len > 0U) {
		size_t chunk = MIN(len, HSE_RANDOM_MAX_LEN);

		ret = entropy_hse_request_poll(dev, chunk);
		if ((ret == -EAGAIN) && (++retries < HSE_RETRIES)) {
			k_busy_wait(USEC_PER_MSEC);
			continue;
		}
		if (ret != 0) {
			break;
		}

		memcpy(buf, hse_buf, chunk);
		buf += chunk;
		len -= chunk;
	}

	k_sem_give(&data->lock);

	return (ret == 0) ? total : ret;
}

static void entropy_hse_isr(const struct device *dev)
{
	const struct entropy_hse_config *cfg = dev->config;
	struct entropy_hse_data *data = dev->data;

	if ((sys_read32(cfg->base + MU_RSR) & BIT(HSE_CHANNEL)) != 0U) {
		/* The flag stays set until the response is read: mask it until the next request */
		sys_clear_bit(cfg->base + MU_RCR, HSE_CHANNEL);
		k_sem_give(&data->done);
	}
}

static int entropy_hse_init(const struct device *dev)
{
	const struct entropy_hse_config *cfg = dev->config;
	struct entropy_hse_data *data = dev->data;

	k_sem_init(&data->lock, 1, 1);
	k_sem_init(&data->done, 0, 1);

	/* Not checked for the HSE here: it may still be starting. Requests wait for it. */
	sys_clear_bit(cfg->base + MU_RCR, HSE_CHANNEL);
	cfg->irq_config();

	return 0;
}

static DEVICE_API(entropy, entropy_hse_api) = {
	.get_entropy = entropy_hse_get_entropy,
	.get_entropy_isr = entropy_hse_get_entropy_isr,
};

BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) <= 1,
	     "one instance: the request buffers are shared");

#define ENTROPY_HSE_INIT(n)                                                                    \
	static void entropy_hse_irq_config_##n(void)                                           \
	{                                                                                      \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), entropy_hse_isr,        \
			    DEVICE_DT_INST_GET(n), 0);                                         \
		irq_enable(DT_INST_IRQN(n));                                                   \
	}                                                                                      \
                                                                                               \
	static const struct entropy_hse_config entropy_hse_config_##n = {                      \
		.base = DT_INST_REG_ADDR(n),                                                   \
		.irq_config = entropy_hse_irq_config_##n,                                      \
	};                                                                                     \
                                                                                               \
	static struct entropy_hse_data entropy_hse_data_##n;                                   \
                                                                                               \
	DEVICE_DT_INST_DEFINE(n, entropy_hse_init, NULL, &entropy_hse_data_##n,                \
			      &entropy_hse_config_##n, PRE_KERNEL_1,                           \
			      CONFIG_ENTROPY_INIT_PRIORITY, &entropy_hse_api);

DT_INST_FOREACH_STATUS_OKAY(ENTROPY_HSE_INIT)
