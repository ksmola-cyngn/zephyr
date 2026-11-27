/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#define DT_DRV_COMPAT nxp_s32_hse

#include <string.h>

#include <zephyr/cache.h>
#include <zephyr/device.h>
#include <zephyr/drivers/firmware/nxp_s32_hse/nxp_s32_hse.h>
#include <zephyr/irq.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>
#include <zephyr/sys/sys_io.h>
#include <zephyr/sys/util.h>

LOG_MODULE_REGISTER(nxp_s32_hse, CONFIG_LOG_DEFAULT_LEVEL);

/* Messaging unit, host side (MUB) */
#define MU_FSR    0x104U
#define MU_TSR    0x124U
#define MU_RCR    0x128U
#define MU_RSR    0x12CU
#define MU_TR(ch) (0x200U + 4U * (ch))
#define MU_RR(ch) (0x280U + 4U * (ch))

/* Channel 0 is for HSE administration services */
#define HSE_CHANNEL 1U

struct nxp_s32_hse_config {
	mem_addr_t base;
	void (*irq_config)(void);
};

struct nxp_s32_hse_data {
	struct k_sem lock;
	struct k_sem done;
};

/*
 * The HSE reads the descriptor through the system bus, past the D-cache. Cache-line aligned
 * and sized so flushing it touches nothing else.
 */
static uint8_t hse_desc[NXP_S32_HSE_DESC_MAX] __aligned(32);

BUILD_ASSERT((NXP_S32_HSE_DESC_MAX % 32U) == 0U);
BUILD_ASSERT(DT_NUM_INST_STATUS_OKAY(DT_DRV_COMPAT) <= 1, "one instance: shared descriptor");

uint16_t nxp_s32_hse_status(const struct device *dev)
{
	const struct nxp_s32_hse_config *cfg = dev->config;

	return (uint16_t)(sys_read32(cfg->base + MU_FSR) >> 16);
}

static bool hse_channel_free(mem_addr_t base)
{
	return ((sys_read32(base + MU_FSR) & BIT(HSE_CHANNEL)) == 0U) &&
	       ((sys_read32(base + MU_TSR) & BIT(HSE_CHANNEL)) != 0U) &&
	       ((sys_read32(base + MU_RSR) & BIT(HSE_CHANNEL)) == 0U);
}

static int hse_rsp_to_errno(uint32_t rsp)
{
	switch (rsp) {
	case NXP_S32_HSE_RSP_OK:
		return 0;
	case NXP_S32_HSE_RSP_RNG_INIT_IN_PROGRESS:
		return -EAGAIN;
	case NXP_S32_HSE_RSP_NOT_ALLOWED:
		return -EPERM;
	case NXP_S32_HSE_RSP_INVALID_PARAM:
		return -EINVAL;
	case NXP_S32_HSE_RSP_NOT_SUPPORTED:
		return -ENOTSUP;
	default:
		return -EIO;
	}
}

/* Called with the lock held */
static int hse_send(const struct device *dev, const void *desc, size_t len)
{
	const struct nxp_s32_hse_config *cfg = dev->config;

	if ((nxp_s32_hse_status(dev) & NXP_S32_HSE_STATUS_INIT_OK) == 0U) {
		return -EAGAIN;
	}
	if ((sys_read32(cfg->base + MU_RSR) & BIT(HSE_CHANNEL)) != 0U) {
		/* Late response to a request that timed out: drop it */
		(void)sys_read32(cfg->base + MU_RR(HSE_CHANNEL));
	}
	if (!hse_channel_free(cfg->base)) {
		return -EBUSY;
	}

	memcpy(hse_desc, desc, len);
	memset(&hse_desc[len], 0, sizeof(hse_desc) - len);
	sys_cache_data_flush_range(hse_desc, sizeof(hse_desc));

	sys_write32((uint32_t)(uintptr_t)hse_desc, cfg->base + MU_TR(HSE_CHANNEL));

	return 0;
}

static int hse_finish(const struct device *dev, uint32_t *rsp)
{
	const struct nxp_s32_hse_config *cfg = dev->config;
	uint32_t r = sys_read32(cfg->base + MU_RR(HSE_CHANNEL));
	int ret = hse_rsp_to_errno(r);

	if (rsp != NULL) {
		*rsp = r;
	}
	if ((ret != 0) && (ret != -EAGAIN)) {
		LOG_DBG("service 0x%08x: response 0x%08x",
			((const struct nxp_s32_hse_srv_hdr *)hse_desc)->srv_id, r);
	}

	return ret;
}

int nxp_s32_hse_request(const struct device *dev, const void *desc, size_t len, uint32_t *rsp,
			k_timeout_t timeout)
{
	const struct nxp_s32_hse_config *cfg = dev->config;
	struct nxp_s32_hse_data *data = dev->data;
	int ret;

	if (len > NXP_S32_HSE_DESC_MAX) {
		return -EINVAL;
	}

	k_sem_take(&data->lock, K_FOREVER);

	k_sem_reset(&data->done);
	ret = hse_send(dev, desc, len);
	if (ret != 0) {
		goto out;
	}
	sys_set_bit(cfg->base + MU_RCR, HSE_CHANNEL);

	if (k_sem_take(&data->done, timeout) != 0) {
		/* The response may still come; leave the channel to finish it */
		sys_clear_bit(cfg->base + MU_RCR, HSE_CHANNEL);
		LOG_ERR("no response to service 0x%08x",
			((const struct nxp_s32_hse_srv_hdr *)desc)->srv_id);
		ret = -ETIMEDOUT;
		goto out;
	}

	ret = hse_finish(dev, rsp);
out:
	k_sem_give(&data->lock);

	return ret;
}

int nxp_s32_hse_request_poll(const struct device *dev, const void *desc, size_t len,
			     uint32_t *rsp, uint32_t timeout_us)
{
	const struct nxp_s32_hse_config *cfg = dev->config;
	struct nxp_s32_hse_data *data = dev->data;
	int ret;

	if (len > NXP_S32_HSE_DESC_MAX) {
		return -EINVAL;
	}

	if (k_sem_take(&data->lock, K_NO_WAIT) != 0) {
		return -EBUSY;
	}

	ret = hse_send(dev, desc, len);
	if (ret != 0) {
		goto out;
	}

	if (!WAIT_FOR((sys_read32(cfg->base + MU_RSR) & BIT(HSE_CHANNEL)) != 0U, timeout_us,
		      NULL)) {
		ret = -ETIMEDOUT;
		goto out;
	}

	ret = hse_finish(dev, rsp);
out:
	k_sem_give(&data->lock);

	return ret;
}

static void nxp_s32_hse_isr(const struct device *dev)
{
	const struct nxp_s32_hse_config *cfg = dev->config;
	struct nxp_s32_hse_data *data = dev->data;

	if ((sys_read32(cfg->base + MU_RSR) & BIT(HSE_CHANNEL)) != 0U) {
		/* The flag stays set until the response is read: mask it until the next request */
		sys_clear_bit(cfg->base + MU_RCR, HSE_CHANNEL);
		k_sem_give(&data->done);
	}
}

static int nxp_s32_hse_init(const struct device *dev)
{
	const struct nxp_s32_hse_config *cfg = dev->config;
	struct nxp_s32_hse_data *data = dev->data;

	k_sem_init(&data->lock, 1, 1);
	k_sem_init(&data->done, 0, 1);

	/* Not checked for the HSE firmware here: it may still be starting */
	sys_clear_bit(cfg->base + MU_RCR, HSE_CHANNEL);
	cfg->irq_config();

	return 0;
}

#define NXP_S32_HSE_INIT(n)                                                                    \
	static void nxp_s32_hse_irq_config_##n(void)                                           \
	{                                                                                      \
		IRQ_CONNECT(DT_INST_IRQN(n), DT_INST_IRQ(n, priority), nxp_s32_hse_isr,        \
			    DEVICE_DT_INST_GET(n), 0);                                         \
		irq_enable(DT_INST_IRQN(n));                                                   \
	}                                                                                      \
                                                                                               \
	static const struct nxp_s32_hse_config nxp_s32_hse_config_##n = {                      \
		.base = DT_INST_REG_ADDR(n),                                                   \
		.irq_config = nxp_s32_hse_irq_config_##n,                                      \
	};                                                                                     \
                                                                                               \
	static struct nxp_s32_hse_data nxp_s32_hse_data_##n;                                   \
                                                                                               \
	DEVICE_DT_INST_DEFINE(n, nxp_s32_hse_init, NULL, &nxp_s32_hse_data_##n,                \
			      &nxp_s32_hse_config_##n, PRE_KERNEL_1,                           \
			      CONFIG_NXP_S32_HSE_INIT_PRIORITY, NULL);

DT_INST_FOREACH_STATUS_OKAY(NXP_S32_HSE_INIT)
