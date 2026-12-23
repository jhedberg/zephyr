# SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.28.0)

# The controller of the tests is the one of ../host_async
list(APPEND DTS_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../host_async)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(host_async_gap)

target_sources(app PRIVATE
  ../host_async/src/ctlr.c
  src/adv.c
  src/common.c
  src/connect.c
  src/ctlr_le.c
  src/disable.c
  src/equiv.c
  src/ops.c
  src/scan.c
)
target_sources_ifdef(CONFIG_BT_EXT_ADV app PRIVATE src/set.c)
target_sources_ifdef(CONFIG_BT_PRIVACY app PRIVATE src/rpa.c)

target_include_directories(app PRIVATE
  # The suites use internal headers of the Host
  ${ZEPHYR_BASE}/subsys/bluetooth
  ${ZEPHYR_BASE}/subsys/bluetooth/host
  ../host_async/src
)
