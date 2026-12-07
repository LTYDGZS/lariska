# SPDX-License-Identifier: MIT
#
# 所有源文件放在同一个 zephyr 库，避免跨库符号和同名目标冲突

if(CONFIG_ZMK_INPUT_PROCESSOR_THRESHOLD_ACCEL OR CONFIG_ZMK_BEHAVIOR_TA_BTN OR CONFIG_ZMK_INPUT_PROCESSOR_DYNAMIC_CPI)
  zephyr_library()

  if(CONFIG_ZMK_INPUT_PROCESSOR_THRESHOLD_ACCEL)
    zephyr_library_sources(src/threshold_accel.c)
  endif()

  if(CONFIG_ZMK_BEHAVIOR_TA_BTN)
    zephyr_library_sources(src/btn_remap.c)
  endif()

  if(CONFIG_ZMK_INPUT_PROCESSOR_DYNAMIC_CPI)
    zephyr_library_sources(src/dynamic_cpi.c)
  endif()
endif()
