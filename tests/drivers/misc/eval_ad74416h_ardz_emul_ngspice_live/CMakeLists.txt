# Copyright (c) 2026 Terraflow Energy Europe
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(eval_ad74416h_ardz_emul_ngspice_live)

target_sources(app PRIVATE src/main.c)
target_compile_definitions(app PRIVATE NETLIST_DIR="${CMAKE_CURRENT_SOURCE_DIR}/netlists")

# An IBIS file with the AD74416H GPIO_x models, such as ADI's ad74416h.ibs,
# for one more check. It is not part of the tree.
if(DEFINED ENV{EVAL_EMUL_IBIS_VENDOR})
  target_compile_definitions(app PRIVATE IBIS_VENDOR="$ENV{EVAL_EMUL_IBIS_VENDOR}")
endif()
