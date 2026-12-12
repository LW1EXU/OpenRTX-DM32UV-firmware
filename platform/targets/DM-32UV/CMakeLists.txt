# SPDX-FileCopyrightText: Copyright 2026 OpenRTX Contributors
#
# SPDX-License-Identifier: GPL-3.0-or-later
#
# OpenRTX for the Baofeng DM-32UV (HR_C7000 / CK803S), on the miosix board
# hrc7000_dm32uv.  Built the same way as the HD2 target next door.
#
# Phase 1 scope: display, backlight, keypad, encoder, LEDs, RTC, battery,
# settings storage in the data flash and the default UI.  The radio, audio,
# voice prompts and codeplug use stubs, so nothing transmits.
cmake_minimum_required(VERSION 3.21)

set(MIOSIX_KPATH "${CMAKE_CURRENT_SOURCE_DIR}/../../../../miosix-kernel/miosix"
    CACHE PATH "Path to the miosix kernel tree")
set(CMAKE_TOOLCHAIN_FILE ${MIOSIX_KPATH}/cmake/Toolchains/gcc-csky.cmake)
set(CMAKE_BUILD_TYPE "Release")

project(OpenRtxDm32uv C CXX ASM)

set(MIOSIX_BOARD hrc7000_dm32uv)
set(MIOSIX_USER_CONFIG_PATH ${MIOSIX_KPATH}/config)

add_subdirectory(${MIOSIX_KPATH} miosix EXCLUDE_FROM_ALL)

# OpenRTX repo root: this dir is <root>/platform/targets/DM-32UV, so up 3.
set(ORTX ${CMAKE_SOURCE_DIR}/../../..)

# --- Hardware-agnostic OpenRTX core (the HD2 list) --------------------------
set(ORTX_CORE
    ${ORTX}/openrtx/src/core/state.c
    ${ORTX}/openrtx/src/core/threads.c
    ${ORTX}/openrtx/src/core/battery.c
    ${ORTX}/openrtx/src/core/graphics.c
    ${ORTX}/openrtx/src/core/input.c
    ${ORTX}/openrtx/src/core/utils.c
    ${ORTX}/openrtx/src/core/queue.c
    ${ORTX}/openrtx/src/core/chan.c
    ${ORTX}/openrtx/src/core/gps.c
    ${ORTX}/openrtx/src/core/cps.c
    ${ORTX}/openrtx/src/core/crc.c
    ${ORTX}/openrtx/src/core/datetime.c
    ${ORTX}/openrtx/src/core/openrtx.c
    ${ORTX}/openrtx/src/core/data_conversion.c
    ${ORTX}/openrtx/src/core/nvmem_access.c
    ${ORTX}/openrtx/src/core/memory_profiling.cpp
    ${ORTX}/openrtx/src/core/audio_path.cpp
    ${ORTX}/openrtx/src/core/audio_stream.c
    ${ORTX}/openrtx/src/core/voicePromptUtils.c)

# --- Default UI -------------------------------------------------------------
set(ORTX_UI
    ${ORTX}/openrtx/src/ui/default/ui.c
    ${ORTX}/openrtx/src/ui/default/ui_main.c
    ${ORTX}/openrtx/src/ui/default/ui_menu.c
    ${ORTX}/openrtx/src/ui/default/ui_strings.c)

# --- DM-32UV platform and drivers -------------------------------------------
set(ORTX_DM32UV
    ${ORTX}/platform/targets/DM-32UV/platform.c
    ${ORTX}/platform/targets/DM-32UV/hwconfig.c
    ${ORTX}/platform/drivers/display/ST7789V_DM32UV.c
    ${ORTX}/platform/drivers/keyboard/keyboard_DM32UV.cpp
    ${ORTX}/platform/drivers/backlight/backlight_DM32UV.cpp
    ${ORTX}/platform/drivers/GPIO/gpio_hrc7000.cpp
    ${ORTX}/platform/mcu/HR_C7000/drivers/rtc_hd2.c
    ${ORTX}/platform/mcu/HR_C7000/drivers/i2c_hrc7000.c
    ${ORTX}/platform/drivers/ADC/adcHrc7000.c
    ${ORTX}/platform/drivers/SPI/spi_hrc7000.c
    ${ORTX}/platform/drivers/NVM/W25Qx.c
    ${ORTX}/platform/drivers/NVM/eeep.c
    ${ORTX}/platform/drivers/NVM/nvmem_DM32UV.c
    ${ORTX}/platform/mcu/HR_C7000/drivers/delays.cpp)

# --- Radio task with stub hardware ------------------------------------------
# rtx.cpp and the FM mode run against the radio and audio stubs: the UI works,
# the radio stays silent and never keys the transmitter.
set(ORTX_RADIO
    ${ORTX}/openrtx/src/rtx/rtx.cpp
    ${ORTX}/openrtx/src/rtx/OpMode_FM.cpp
    ${ORTX}/platform/drivers/stubs/radio_stub.c
    ${ORTX}/platform/drivers/stubs/audio_stub.c)

set(ORTX_STUBS
    ${ORTX}/platform/drivers/stubs/cps_io_stub.c
    ${ORTX}/platform/targets/DM-32UV/dm32uv_stubs.c)

set(ORTX_LIBS
    ${ORTX}/lib/minmea/minmea.c
    ${ORTX}/lib/QRCode/qrcode.c)

add_executable(openrtx_dm32uv
    ${ORTX}/openrtx/src/main.c
    ${ORTX_CORE} ${ORTX_UI} ${ORTX_DM32UV} ${ORTX_RADIO} ${ORTX_STUBS}
    ${ORTX_LIBS})

target_include_directories(openrtx_dm32uv PRIVATE
    ${CMAKE_SOURCE_DIR}
    ${ORTX}/openrtx/include
    ${ORTX}/platform
    ${ORTX}/platform/targets/DM-32UV
    ${ORTX}/platform/mcu/HR_C7000
    ${ORTX}/lib/minmea/include
    ${ORTX}/lib/QRCode/include)

# APB runs at 84 MHz here (42 MHz on the HD2): the PWM clock and the I2C2
# timing the RTC bus needs (RadioFoundry hardware-dm32.md 3.3).
if(NOT DEFINED GIT_VERSION)
    set(GIT_VERSION "dm32uv-dev")
endif()
target_compile_definitions(openrtx_dm32uv PRIVATE
    PLATFORM_DM32UV _MIOSIX FONT_UBUNTU_REGULAR timegm=mktime
    PWM_TIMER_HZ=84000000u I2C_SCL_HCNT=0x61u I2C_SCL_LCNT=0x68u
    "GIT_VERSION=\"${GIT_VERSION}\"")

miosix_link_target(openrtx_dm32uv)
