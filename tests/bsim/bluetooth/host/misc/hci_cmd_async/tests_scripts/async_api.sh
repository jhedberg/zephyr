#!/usr/bin/env bash
# SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
# SPDX-License-Identifier: Apache-2.0

source ${ZEPHYR_BASE}/tests/bsim/sh_common.source

# The asynchronous operations of the Host with a peer: a GATT client that finds,
# reads, writes and subscribes, and that sends SDUs on an L2CAP channel.
simulation_id="${BOARD_TS}_async_api"
verbosity_level=2

cd ${BSIM_OUT_PATH}/bin

test_exe=bs_${BOARD_TS}_tests_bsim_bluetooth_host_misc_hci_cmd_async_prj_conf

Execute ./${test_exe} -v=${verbosity_level} -s=${simulation_id} -d=0 -testid=async_api_client

Execute ./${test_exe} -v=${verbosity_level} -s=${simulation_id} -d=1 -testid=async_api_server

Execute ./bs_2G4_phy_v1 -v=${verbosity_level} -s=${simulation_id} \
  -D=2 -sim_length=60e6 $@

wait_for_background_jobs
