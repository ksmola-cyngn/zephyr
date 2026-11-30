/*
 * Copyright The Zephyr Project Contributors
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef _NXP_S32_COMMON_MC_RGM_H_
#define _NXP_S32_COMMON_MC_RGM_H_

#include <stdint.h>

/**
 * @brief Reset status as MC_RGM latched it for this boot.
 *
 * The MC_RGM driver clears DES and FES at initialization, so that the next boot sees only
 * the next reset. It keeps what it found; this returns that.
 *
 * @param des Destructive Event Status at boot.
 * @param fes Functional / External Reset Status at boot.
 */
void mc_rgm_reset_status(uint32_t *des, uint32_t *fes);

/** @brief Forget the reset status kept at boot. */
void mc_rgm_reset_status_clear(void);

#endif /* _NXP_S32_COMMON_MC_RGM_H_ */
