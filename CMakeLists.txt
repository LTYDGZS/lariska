# SPDX-License-Identifier: MIT
#
# 只调用一次 zephyr_library()，两个源文件放进同一个库
# 避免：1) 同名目标冲突  2) 跨库符号链接失败

if(CONFIG_ZMK_INPUT_PROCESSOR_THRESHOLD_ACCEL OR CONFIG_ZMK_BEHAVIOR_TA_BTN)
  zephyr_library()

  if(CONFIG_ZMK_INPUT_PROCESSOR_THRESHOLD_ACCEL)
    zephyr_library_sources(src/threshold_accel.c)
  endif()

  if(CONFIG_ZMK_BEHAVIOR_TA_BTN)
    zephyr_library_sources(src/btn_remap.c)
  endif()
endif()
