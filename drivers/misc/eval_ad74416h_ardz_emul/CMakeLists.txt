# Copyright (c) 2026 Terraflow Energy Europe
# SPDX-License-Identifier: Apache-2.0

zephyr_library()
zephyr_library_sources(eval_ad74416h_ardz_emul.c)
zephyr_library_sources_ifdef(CONFIG_EVAL_AD74416H_ARDZ_EMUL_SHELL eval_ad74416h_ardz_emul_shell.c)
zephyr_include_directories(.)

if(CONFIG_EVAL_AD74416H_ARDZ_EMUL_SPICE)
  zephyr_library_sources(eval_ad74416h_ardz_emul_wave.c eval_ad74416h_ardz_emul_rec.c)
  target_sources(native_simulator INTERFACE eval_ad74416h_ardz_emul_native.c)
endif()

if(CONFIG_EVAL_AD74416H_ARDZ_EMUL_NGSPICE)
  zephyr_library_sources(eval_ad74416h_ardz_emul_ngspice.c)
  target_sources(native_simulator INTERFACE eval_ad74416h_ardz_emul_ngspice_native.c)
  # dlopen() is in libdl before glibc 2.34
  target_link_options(native_simulator INTERFACE "-ldl")
endif()
