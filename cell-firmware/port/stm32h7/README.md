# Cell controller board: STM32H743 set-up (Nucleo-H743ZI2)

`app.cpp` connects the tested controller in `../../core` to the board. It is
written against ST's STM32H7 HAL. It has only been compiled against stub HAL
headers on a PC and has **not run on a board yet**, so expect small fixes on
the first build.

The Nucleo-H743ZI2 is the same board the earlier plan used. Any STM32H7 or
STM32G4 board with FDCAN and a UART works; only the pins change.

## 1. CubeMX settings

New project for **NUCLEO-H743ZI2**, peripherals initialised to defaults,
target language **C++**. Then:

| Peripheral | Setting |
| --- | --- |
| **FDCAN1** | Classic mode, PD0 = RX, PD1 = TX, to a 3.3 V CAN transceiver (TCAN1042V / SN65HVD230 module). Kernel clock 80 MHz. Nominal prescaler 1, time seg 1 = 63, time seg 2 = 16, SJW 16 → **1 Mbit/s**, 80 % sample point. Std filters 1. Rx FIFO 0 elements **64** (8 STATUS + up to 8 TELEM per 4 ms), Tx FIFO queue **16** (8 CMD + SYNC per cycle). |
| **USART3** | Already on the ST-LINK USB port (PD8/PD9). Asynchronous, **921600 baud**, 8N1. USART3 global interrupt on. |
| **TIM6** | **1 kHz** update interrupt (240 MHz timer clock: prescaler 239, period 999). |
| **TIM3 CH1** | Gripper servo PWM: 1 MHz count, period 19999 (20 ms). |
| **IWDG1** | About 50 ms. Refreshed every tick: a hung controller stops sending CMD, every drive then holds on its own after 20 ms. |
| **GPIO in** | `ESTOP_IN` (PF13), `POWER_IN` (PF14), pull-up, through PC817 optos from 24 V. |
| **GPIO out** | `BRAKE_OUT` (PF12, start low; unused until brakes exist). LD1 is already defined. |

The CAN bus is one twisted pair from the cell controller through all eight
joint boards, **120 Ω at both ends** (controller and the C-axis board), with
48 V and ground in the same cable.

## 2. Add the code

1. Add `cell-firmware/core/*.cpp`, `common/` and this folder's `app.cpp` to the
   project. Add `cell-firmware/core` and `common` to the include paths.
2. In `main.c`: `#include "app.h"` in *USER CODE BEGIN Includes*,
   `app_init();` in *USER CODE BEGIN 2*, `app_loop();` in the `while (1)` loop.
3. Build with C++17 and `-O2`.

## 3. First run

1. Joint boards powered and calibrated one at a time first (see
   `joint-firmware/port/stm32g4/README.md`).
2. Arm **on its support stand**, bed empty.
3. `python host/examples/run_demo.py --port /dev/ttyACM0` (COM5 on Windows)
   runs the same demo it runs on the simulator. It homes, prints the eight
   angles and asks you to confirm they match the arm before it enables.
4. For a bench with fewer drives, change `ControllerOptions()` at the bottom
   of `app.cpp` to `ControllerOptions{0x02}` (J2 only) and so on.

## No brakes on Rev B

On any fault the healthy drives **hold** with their bridges on, and keep
holding after CLEAR_FAULT. Only DISABLE switches them off, and then J2 and J3
fall. Support the arm before sending DISABLE, and keep a hand on the e-stop
during every first move. Holding brakes (or at least a mechanical stand
that the arm parks on) should be added before the arm runs unattended.
