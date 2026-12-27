# Joint drive board: STM32G4 set-up

`app.cpp` connects the tested drive code in `../../core` to the board. It is
written against ST's STM32G4 HAL. It has only been compiled against stub HAL
headers on a PC and has **not run on a board yet**, so expect small fixes on
the first build. Check every pin against the joint board schematic.

The target is an **STM32G474RE** (170 MHz, 512 KB). A G431 works too if the
code fits; only the flash page address changes, and it is worked out
automatically.

## 1. CubeMX settings

Clock: HSE crystal → PLL → **SYSCLK 170 MHz**. FDCAN kernel clock **80 MHz**
(PLLQ) or 160 MHz, see the CAN row.

| Peripheral | Setting |
| --- | --- |
| **TIM1** (bridge) | Clock 170 MHz, prescaler 0, **counter mode center aligned 1**, period **4250** (20 kHz). CH1, CH2, CH3: *PWM Generation CHx CHxN*, PWM mode 1, polarity high. **Dead time** about 200 ns (DTG = 34 at 170 MHz; the DRV8353S adds its own 100 ns). Break input off for the first build. Main output (MOE) is switched by the code. **CH4**: *PWM Generation No Output*, PWM mode 2, pulse 4249. **TRGO2 = OC4REF rising edge**. |
| **ADC1** | 12 bit, right aligned. Injected conversions: **4 ranks**, external trigger **TIM1 TRGO2**, rising edge. Rank 1 phase A shunt, rank 2 Hall cos, rank 3 bus voltage divider, rank 4 winding NTC. Sampling time 6.5 cycles for the shunts, 24.5 for the rest. Enable the ADC1_2 global interrupt. |
| **ADC2** | Same trigger. Rank 1 phase B shunt, rank 2 phase C shunt, rank 3 Hall sin, rank 4 board NTC. No interrupt (the ADC1 interrupt reads both). |
| **FDCAN1** | Classic CAN, **1 Mbit/s**. With an 80 MHz kernel clock: nominal prescaler 1, time seg 1 = 63, time seg 2 = 16, SJW 16 (80 % sample point). Std filters: **3**. Rx FIFO 0 elements 16, Tx FIFO queue 8. Enable FDCAN1 interrupt 0. |
| **SPI3** (DRV8353S) | Full-duplex master, **16 bit**, **CPOL low, CPHA 2nd edge (mode 1)**, about 5 MHz (≤ 10 MHz), software NSS on a GPIO labelled `DRV_CS` (start high). |
| **SPI2** (BiSS-C) | Receive and transmit master, 8 bit, **CPOL high, CPHA 2nd edge (mode 3)**, **2.5 MHz** (prescaler 64 at 170 MHz gives 2.66 MHz). SCK → RS422 driver → encoder MA. Encoder SLO → RS422 receiver → MISO. MOSI unused. |
| **TIM6** | 1 kHz update interrupt (prescaler 169, period 999). |
| **IWDG** | Prescaler 32, reload about 100 (≈ 100 ms at 32 kHz LSI). Refreshed by the 1 kHz tick. |
| **GPIO out** | `DRV_EN` (start low), `DRV_CS` (start high), `CHOPPER` (start low, brake resistor switch), `LED`, `DEBUG` (spare pin for a scope: high while the current loop runs). |
| **GPIO in** | `DRV_FAULT` (DRV8353S nFAULT, pull-up), `NODE0`, `NODE1`, `NODE2` (node jumpers, pull-up). |

**NVIC priorities:** ADC1_2 = 0, TIM6 = 5, FDCAN1 IT0 = 5. TIM6 and FDCAN must
share a priority (see the comment at the top of `app.cpp`).

**Linker script:** shorten the `FLASH` region by 2 KB so the last page is free
for parameters.

## 2. Add the code

1. Add `joint-firmware/core/*.cpp`, `common/` and this folder's `app.cpp` to
   the project. Add `joint-firmware/core` and `common` to the include paths.
2. In `main.c`: `#include "app.h"` in *USER CODE BEGIN Includes*,
   `app_init();` in *USER CODE BEGIN 2*, `app_loop();` in the `while (1)` loop.
3. Compiler: C++17, `-O2`, hardware FPU (`-mfpu=fpv4-sp-d16 -mfloat-abi=hard`).
   The drive uses `float` throughout so the FPU does the work.
4. After the first build, put a scope on `DEBUG`: the high time is the current
   loop's run time. It must stay under about 25 us (half the PWM period).

## 3. First power-up (follow the J2 guide's order)

1. **No motor, current-limited supply at 48 V, 0.2 A.** The board should draw
   only its own current. The LED blinks slowly. A fast blink means the
   DRV8353S did not read back its settings: check SPI3 and `DRV_EN`.
2. **Node number.** A blank board takes its node from the `NODE0..2` jumpers
   (J1 = none fitted, J2 = NODE0, ... C = all three). After the first save
   the node lives in flash.
3. **Motor connected, arm supported on the stand, 1 A limit.** Connect a
   USB-CAN adapter and run
   `python host/examples/joint_bench.py --node 2 calibrate`. It takes about 13 s: the
   rotor is turned slowly with d-axis current while the code fits the Hall
   offsets and gains, the Hall direction, the commutation offset and the
   gear direction, and checks the 29:1 (or 25/19/17:1) ratio against the
   output encoder. The simulator's `j2_bench` shows what a good run looks
   like (`docs/plots/j2_bench.png`).
4. **Save** with `joint_bench.py --node 2 save` (bridge off).
5. **Measure the motor** (resistance, inductance, back-EMF constant) and write
   them with `joint_bench.py --node 2 set r_phase 0.047` and so on: the values in `params.cpp` marked *estimate* come from the
   design data, not from a real motor.
6. **Current step** at 2 A, then 10 A, arm still supported. Compare with the
   simulated step.
7. Only then let the cell controller enable the joint.

## Still to check on the board

* The DRV8353S register fields in `core/drv8353.cpp` against data sheet
  SLVSDY6 (gate currents, VDS trip level for the chosen FETs).
* The BiSS-C frame of the encoder actually bought (data bits, status bits,
  processing delay) against `core/biss.hpp`.
* Which ADC pins the board routes to which signal. The ranks above follow the
  J2 guide's signal list, not a finished layout.
* TIM1 break input from the DRV8353S nFAULT or a comparator, once the first
  tests pass, so an overcurrent stops the PWM in hardware.
