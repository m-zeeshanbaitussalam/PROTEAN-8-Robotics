#!/bin/sh
# Compile-check the STM32 board glue on a PC against tools/hal_stub/main.h.
# This only proves the glue matches the firmware core's interfaces; the real
# build is in STM32CubeIDE (see the port READMEs).
set -e
cd "$(dirname "$0")/.."
CXX=${CXX:-g++}
$CXX -std=c++17 -fsyntax-only -Wall -Wextra -Itools/hal_stub -Ijoint-firmware/core -Icommon joint-firmware/port/stm32g4/app.cpp
$CXX -std=c++17 -fsyntax-only -Wall -Wextra -Itools/hal_stub -Icell-firmware/core -Icommon cell-firmware/port/stm32h7/app.cpp
echo "both ports compile against the HAL stub"
