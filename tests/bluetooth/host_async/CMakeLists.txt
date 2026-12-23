# SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.28.0)

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(host_async)

target_include_directories(app PRIVATE ${ZEPHYR_BASE}/subsys/bluetooth)
target_sources(app PRIVATE
  src/common.c
  src/core.c
  src/ctlr.c
  src/disconnect.c
  src/gatt.c
  src/hostile.c
  src/l2cap.c
  src/peer.c
)
target_sources_ifdef(CONFIG_CPP app PRIVATE src/cxx.cpp)
