# SPDX-License-Identifier: MIT

if(CONFIG_ZMK_INPUT_PROCESSOR_THRESHOLD_ACCEL)
  zephyr_library()
  zephyr_library_sources(src/threshold_accel.c)
endif()
