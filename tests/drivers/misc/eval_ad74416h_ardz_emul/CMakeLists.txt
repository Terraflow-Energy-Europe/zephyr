# Copyright (c) 2026 Terraflow Energy Europe
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(eval_ad74416h_ardz_emul)

target_sources(app PRIVATE src/main.c src/shell.c src/spice.c)
