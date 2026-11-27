/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

/**
 * @file
 * @brief Requests to the NXP S32 HSE firmware
 *
 * One request at a time, on one channel of one HSE messaging unit. The request descriptor
 * is copied by the driver. Buffers the descriptor points to are the caller's: they must be
 * in memory the HSE can reach (system SRAM, not TCM), and the caller handles the D-cache
 * for them.
 */

#ifndef ZEPHYR_INCLUDE_DRIVERS_FIRMWARE_NXP_S32_HSE_H_
#define ZEPHYR_INCLUDE_DRIVERS_FIRMWARE_NXP_S32_HSE_H_

#include <stddef.h>
#include <stdint.h>

#include <zephyr/device.h>
#include <zephyr/kernel.h>
#include <zephyr/sys/util.h>

#ifdef __cplusplus
extern "C" {
#endif

/** Largest request descriptor, in bytes */
#define NXP_S32_HSE_DESC_MAX 64U

/** @name HSE status (upper half of MU FSR)
 * @{
 */
#define NXP_S32_HSE_STATUS_RNG_INIT_OK    BIT(5)
#define NXP_S32_HSE_STATUS_INIT_OK        BIT(8)
#define NXP_S32_HSE_STATUS_INSTALL_OK     BIT(9)
#define NXP_S32_HSE_STATUS_CUST_SUPER_USER BIT(11)
/** @} */

/** @name HSE service responses
 * @{
 */
#define NXP_S32_HSE_RSP_OK                   0x55A5AA33U
#define NXP_S32_HSE_RSP_INVALID_PARAM        0x55A5A399U
#define NXP_S32_HSE_RSP_NOT_SUPPORTED        0xAA55A11EU
#define NXP_S32_HSE_RSP_NOT_ALLOWED          0xAA55A21CU
#define NXP_S32_HSE_RSP_RNG_INIT_IN_PROGRESS 0x33D7D92AU
/** @} */

/** @brief Header of every request descriptor */
struct nxp_s32_hse_srv_hdr {
	/** Service ID */
	uint32_t srv_id;
	/** Service metadata, reserved */
	uint32_t meta;
};

/**
 * @brief Send a request and wait for the response.
 *
 * Thread context only.
 *
 * @param dev HSE device.
 * @param desc Request descriptor, starting with struct nxp_s32_hse_srv_hdr.
 * @param len Descriptor length, at most NXP_S32_HSE_DESC_MAX.
 * @param rsp If not NULL, the raw HSE response.
 * @param timeout How long to wait for the response.
 *
 * @retval 0 The HSE answered NXP_S32_HSE_RSP_OK.
 * @retval -EAGAIN The HSE firmware or its RNG is still starting.
 * @retval -EPERM The HSE refused the request (not allowed).
 * @retval -EINVAL The HSE rejected the parameters, or @p len is too long.
 * @retval -ENOTSUP The HSE firmware doesn't support the service.
 * @retval -ETIMEDOUT No response in time.
 * @retval -EIO Any other response.
 */
int nxp_s32_hse_request(const struct device *dev, const void *desc, size_t len, uint32_t *rsp,
			k_timeout_t timeout);

/**
 * @brief Send a request and poll for the response.
 *
 * Any context. Doesn't wait for another request to finish.
 *
 * @param dev HSE device.
 * @param desc Request descriptor, starting with struct nxp_s32_hse_srv_hdr.
 * @param len Descriptor length, at most NXP_S32_HSE_DESC_MAX.
 * @param rsp If not NULL, the raw HSE response.
 * @param timeout_us How long to poll for the response.
 *
 * @retval -EBUSY Another request is in progress.
 * @return Otherwise as nxp_s32_hse_request().
 */
int nxp_s32_hse_request_poll(const struct device *dev, const void *desc, size_t len,
			     uint32_t *rsp, uint32_t timeout_us);

/**
 * @brief HSE status flags (NXP_S32_HSE_STATUS_*).
 *
 * @param dev HSE device.
 *
 * @return The status flags.
 */
uint16_t nxp_s32_hse_status(const struct device *dev);

#ifdef __cplusplus
}
#endif

#endif /* ZEPHYR_INCLUDE_DRIVERS_FIRMWARE_NXP_S32_HSE_H_ */
