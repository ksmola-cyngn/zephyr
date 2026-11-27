/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/* Debug lock through the HSE firmware, as C40 flash extended operations */

#include <string.h>

#include <zephyr/cache.h>
#include <zephyr/device.h>
#include <zephyr/drivers/firmware/nxp_s32_hse/nxp_s32_hse.h>
#include <zephyr/drivers/flash.h>
#include <zephyr/drivers/flash/nxp_s32_flash_api_extensions.h>
#include <zephyr/internal/syscall_handler.h>
#include <zephyr/kernel.h>
#include <zephyr/logging/log.h>

#include "flash_nxp_s32_hse_ex_op.h"

LOG_MODULE_REGISTER(flash_nxp_s32_hse, CONFIG_FLASH_LOG_LEVEL);

#define HSE_SRV_ID_SET_ATTR            0x00000001U
#define HSE_SRV_ID_GET_ATTR            0x00A50002U
#define HSE_SRV_ID_FORMAT_KEY_CATALOGS 0x00000101U

#define HSE_ATTR_DEBUG_AUTH_MODE  10U
#define HSE_ATTR_APP_DEBUG_KEY    11U
#define HSE_ATTR_SECURE_LIFECYCLE 12U

/* Key group fields */
#define HSE_MU0_MASK       0x01U
#define HSE_KEY_OWNER_ANY  0x00U
#define HSE_KEY_OWNER_CUST 0x01U
#define HSE_KEY_TYPE_AES   0x12U
#define HSE_KEY_TYPE_HMAC  0x20U
#define HSE_KEY_TYPE_ECC_PAIR 0x87U
#define HSE_KEY_TYPE_ECC_PUB  0x88U

/* Groups per catalog, plus the terminating entry. The HSE allows 32 groups in total. */
#define CATALOG_MAX 32U

#define HSE_TIMEOUT K_SECONDS(5)

#define HSE_NODE DT_COMPAT_GET_ANY_STATUS_OKAY(nxp_s32_hse)

struct hse_attr_srv {
	struct nxp_s32_hse_srv_hdr hdr;
	uint16_t attr_id;
	uint8_t reserved[2];
	uint32_t len;
	uint32_t addr;
};

struct hse_format_srv {
	struct nxp_s32_hse_srv_hdr hdr;
	uint32_t nvm;
	uint32_t ram;
};

/* Default catalogs: a few CUST keys in NVM, scratch keys in RAM, all on MU0 */
static const struct flash_nxp_s32_key_group default_nvm[] = {
	{HSE_MU0_MASK, HSE_KEY_OWNER_CUST, HSE_KEY_TYPE_AES, 4U, 256U},
	{HSE_MU0_MASK, HSE_KEY_OWNER_CUST, HSE_KEY_TYPE_HMAC, 2U, 512U},
	{HSE_MU0_MASK, HSE_KEY_OWNER_CUST, HSE_KEY_TYPE_ECC_PUB, 2U, 256U},
	{HSE_MU0_MASK, HSE_KEY_OWNER_CUST, HSE_KEY_TYPE_ECC_PAIR, 1U, 256U},
	{0},
};

static const struct flash_nxp_s32_key_group default_ram[] = {
	{HSE_MU0_MASK, HSE_KEY_OWNER_ANY, HSE_KEY_TYPE_AES, 6U, 256U},
	{HSE_MU0_MASK, HSE_KEY_OWNER_ANY, HSE_KEY_TYPE_HMAC, 2U, 512U},
	{HSE_MU0_MASK, HSE_KEY_OWNER_ANY, HSE_KEY_TYPE_ECC_PUB, 2U, 256U},
	{0},
};

/* Read and written by the HSE past the D-cache: cache-line aligned and sized */
static uint8_t attr_buf[32] __aligned(32);
static struct flash_nxp_s32_key_group cat_buf[2][CATALOG_MAX] __aligned(32);

BUILD_ASSERT(sizeof(struct flash_nxp_s32_key_group) == 8U);
BUILD_ASSERT((sizeof(cat_buf) % 32U) == 0U);

static K_MUTEX_DEFINE(ex_op_lock);

static int hse_attr(uint32_t srv_id, uint16_t attr, size_t len)
{
	const struct hse_attr_srv srv = {
		.hdr.srv_id = srv_id,
		.attr_id = attr,
		.len = len,
		.addr = (uint32_t)(uintptr_t)attr_buf,
	};
	int ret;

	sys_cache_data_flush_and_invd_range(attr_buf, sizeof(attr_buf));
	ret = nxp_s32_hse_request(DEVICE_DT_GET(HSE_NODE), &srv, sizeof(srv), NULL, HSE_TIMEOUT);
	sys_cache_data_invd_range(attr_buf, sizeof(attr_buf));

	return ret;
}

static int get_u8(uint16_t attr, uint8_t *val)
{
	int ret = hse_attr(HSE_SRV_ID_GET_ATTR, attr, 1U);

	*val = attr_buf[0];

	return ret;
}

static int protection_get(struct flash_nxp_s32_protection *p)
{
	int ret;

	memset(p, 0, sizeof(*p));

	ret = get_u8(HSE_ATTR_SECURE_LIFECYCLE, &p->lifecycle);
	if (ret != 0) {
		return ret;
	}

	ret = get_u8(HSE_ATTR_DEBUG_AUTH_MODE, &p->debug_auth);
	if (ret != 0) {
		return ret;
	}

	/* Reading the debug key returns a hash of it, and is refused until it is written */
	ret = hse_attr(HSE_SRV_ID_GET_ATTR, HSE_ATTR_APP_DEBUG_KEY, sizeof(p->debug_key_hash));
	if (ret == 0) {
		p->debug_key_set = true;
		memcpy(p->debug_key_hash, attr_buf, sizeof(p->debug_key_hash));
	} else if (ret != -EPERM) {
		return ret;
	}

	p->key_catalogs_formatted =
		(nxp_s32_hse_status(DEVICE_DT_GET(HSE_NODE)) & NXP_S32_HSE_STATUS_INSTALL_OK) != 0U;

	return 0;
}

static int set_debug_key(const struct flash_nxp_s32_debug_key *key)
{
	uint8_t lc;
	int ret;

	if (!IS_ENABLED(CONFIG_FLASH_NXP_S32_HSE_PROTECTION_PERMANENT)) {
		return -ENOTSUP;
	}

	ret = get_u8(HSE_ATTR_SECURE_LIFECYCLE, &lc);
	if (ret != 0) {
		return ret;
	}
	if (lc != FLASH_NXP_S32_LC_CUST_DEL) {
		return -EPERM;
	}

	memcpy(attr_buf, key->key, sizeof(key->key));
	sys_cache_data_flush_range(attr_buf, sizeof(attr_buf));
	{
		const struct hse_attr_srv srv = {
			.hdr.srv_id = HSE_SRV_ID_SET_ATTR,
			.attr_id = HSE_ATTR_APP_DEBUG_KEY,
			.len = sizeof(key->key),
			.addr = (uint32_t)(uintptr_t)attr_buf,
		};

		ret = nxp_s32_hse_request(DEVICE_DT_GET(HSE_NODE), &srv, sizeof(srv), NULL,
					  HSE_TIMEOUT);
	}

	/* Don't leave the key in RAM */
	memset(attr_buf, 0, sizeof(attr_buf));
	sys_cache_data_flush_range(attr_buf, sizeof(attr_buf));

	if (ret != 0) {
		LOG_ERR("debug key not written (%d)", ret);
	}

	return ret;
}

static int copy_catalog(struct flash_nxp_s32_key_group *dst,
			const struct flash_nxp_s32_key_group *src)
{
	static const struct flash_nxp_s32_key_group end;

	for (size_t i = 0; i < CATALOG_MAX; i++) {
		dst[i] = src[i];
		if (memcmp(&src[i], &end, sizeof(end)) == 0) {
			return 0;
		}
	}

	return -EINVAL;
}

static int format_key_catalogs(const struct flash_nxp_s32_key_catalogs *in)
{
	const struct flash_nxp_s32_key_group *nvm = (in != NULL) ? in->nvm : default_nvm;
	const struct flash_nxp_s32_key_group *ram = (in != NULL) ? in->ram : default_ram;
	const struct hse_format_srv srv = {
		.hdr.srv_id = HSE_SRV_ID_FORMAT_KEY_CATALOGS,
		.nvm = (uint32_t)(uintptr_t)cat_buf[0],
		.ram = (uint32_t)(uintptr_t)cat_buf[1],
	};

	if ((nvm == NULL) || (ram == NULL) || (copy_catalog(cat_buf[0], nvm) != 0) ||
	    (copy_catalog(cat_buf[1], ram) != 0)) {
		return -EINVAL;
	}
	sys_cache_data_flush_range(cat_buf, sizeof(cat_buf));

	return nxp_s32_hse_request(DEVICE_DT_GET(HSE_NODE), &srv, sizeof(srv), NULL,
				   HSE_TIMEOUT);
}

static int advance_lifecycle(uintptr_t lc)
{
	struct flash_nxp_s32_protection p;
	int ret;

	switch (lc) {
	case FLASH_NXP_S32_LC_SIMULATED_OEM_PROD:
	case FLASH_NXP_S32_LC_SIMULATED_IN_FIELD:
		break;
	case FLASH_NXP_S32_LC_OEM_PROD:
	case FLASH_NXP_S32_LC_IN_FIELD:
		if (!IS_ENABLED(CONFIG_FLASH_NXP_S32_HSE_PROTECTION_PERMANENT)) {
			return -ENOTSUP;
		}
		break;
	default:
		return -EINVAL;
	}

	/* Never close the debug port without a key to open it again */
	ret = protection_get(&p);
	if (ret != 0) {
		return ret;
	}
	if (!p.debug_key_set || !p.key_catalogs_formatted) {
		return -EPERM;
	}

	attr_buf[0] = (uint8_t)lc;
	sys_cache_data_flush_range(attr_buf, sizeof(attr_buf));
	{
		const struct hse_attr_srv srv = {
			.hdr.srv_id = HSE_SRV_ID_SET_ATTR,
			.attr_id = HSE_ATTR_SECURE_LIFECYCLE,
			.len = 1U,
			.addr = (uint32_t)(uintptr_t)attr_buf,
		};

		return nxp_s32_hse_request(DEVICE_DT_GET(HSE_NODE), &srv, sizeof(srv), NULL,
					   HSE_TIMEOUT);
	}
}

int flash_nxp_s32_hse_ex_op(const struct device *dev, uint16_t code, const uintptr_t in,
			    void *out)
{
	int ret;

	ARG_UNUSED(dev);

#ifdef CONFIG_USERSPACE
	if (z_syscall_trap()) {
		return -EACCES;
	}
#endif

	if (!device_is_ready(DEVICE_DT_GET(HSE_NODE))) {
		return -ENODEV;
	}

	k_mutex_lock(&ex_op_lock, K_FOREVER);

	switch (code) {
	case FLASH_NXP_S32_EX_OP_PROTECTION_GET:
		ret = (out != NULL) ? protection_get(out) : -EINVAL;
		break;
	case FLASH_NXP_S32_EX_OP_SET_DEBUG_KEY:
		ret = (in != 0U) ? set_debug_key((const struct flash_nxp_s32_debug_key *)in)
				 : -EINVAL;
		break;
	case FLASH_NXP_S32_EX_OP_FORMAT_KEY_CATALOGS:
		ret = format_key_catalogs((const struct flash_nxp_s32_key_catalogs *)in);
		break;
	case FLASH_NXP_S32_EX_OP_ADVANCE_LIFECYCLE:
		ret = advance_lifecycle(in);
		break;
	default:
		ret = -ENOTSUP;
		break;
	}

	k_mutex_unlock(&ex_op_lock);

	return ret;
}
