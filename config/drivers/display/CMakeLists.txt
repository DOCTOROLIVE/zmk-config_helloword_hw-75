# Copyright (c) 2022-2023 XiNGRZ
# SPDX-License-Identifier: MIT

zephyr_library_sources_ifdef(CONFIG_DISPLAY_SW_ROTATE display_sw_rotate.c)
zephyr_library_sources_ifdef(CONFIG_HW75_SSD16XX ssd16xx.c)
# UC8151 驱动按设备树中是否存在 zmk,epd-uc8151 节点决定是否产生代码
# （文件内部有 DT_HAS_COMPAT_STATUS_OKAY 守卫），不依赖 Kconfig 开关，
# 避免 Kconfig 依赖判断异常时静默漏编导致链接期未定义引用。
zephyr_library_sources(epd_uc8151.c)

zephyr_include_directories(${CMAKE_CURRENT_SOURCE_DIR}/include)
