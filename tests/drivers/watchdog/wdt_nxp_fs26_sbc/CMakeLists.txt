# Copyright The Zephyr Project Contributors
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(wdt_nxp_fs26_sbc)

target_sources(app PRIVATE src/main.c src/keep.c src/proto.c)
# The register map and the frame helpers are the driver's own headers.
target_include_directories(app PRIVATE ${ZEPHYR_BASE}/drivers/watchdog)
