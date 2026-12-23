#!/usr/bin/env bash
# SPDX-FileCopyrightText: Copyright (c) 2026 Silicon Laboratories Inc.
# SPDX-License-Identifier: Apache-2.0
set -eu

source ${ZEPHYR_BASE}/tests/bsim/sh_common.source

# A central and a peripheral that start everything they do in callbacks, with
# asynchronous operations, while their private addresses rotate.
verbosity_level=2
simulation_id="${BOARD_TS}_test_async_gap"
exe=bs_${BOARD_TS}_$(guess_test_long_name)_prj_conf

cd ${BSIM_OUT_PATH}/bin

Execute ./${exe} -v=${verbosity_level} -s=${simulation_id} -d=0 -testid=async_gap_central

Execute ./${exe} -v=${verbosity_level} -s=${simulation_id} -d=1 -testid=async_gap_peripheral

Execute ./bs_2G4_phy_v1 -v=${verbosity_level} -s=${simulation_id} \
    -D=2 -sim_length=60e6 $@

wait_for_background_jobs
