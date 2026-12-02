# Copyright The Zephyr Project Contributors
# SPDX-License-Identifier: Apache-2.0

zephyr_library_sources_ifdef(CONFIG_LIN_NXP_S32_LPUART      lin_nxp_s32_lpuart.c)
zephyr_library_sources_ifdef(CONFIG_LIN_NXP_S32_LPUART_EMUL lin_nxp_s32_lpuart_emul.c)
