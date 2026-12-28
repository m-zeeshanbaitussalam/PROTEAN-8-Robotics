# PROTEAN-8-Robotics (Rev B · Active R&D / WIP)

<p align="center"><img src="assets/social_preview.png" alt="PROTEAN-8-Robotics banner" width="100%" /></p>

[![CI](https://github.com/m-zeeshanbaitussalam/PROTEAN-8-Robotics/actions/workflows/ci.yml/badge.svg)](https://github.com/m-zeeshanbaitussalam/PROTEAN-8-Robotics/actions/workflows/ci.yml)
[![Live 3D Viewer](https://img.shields.io/badge/Live%203D%20Demo-GitHub%20Pages-0ea5e9)](https://m-zeeshanbaitussalam.github.io/PROTEAN-8-Robotics/)
[![Rev B Guide](https://img.shields.io/badge/Docs-Rev%20B%20Software%20Guide-6366f1)](https://m-zeeshanbaitussalam.github.io/PROTEAN-8-Robotics/guide.html)
[![Status: WIP](https://img.shields.io/badge/Status-Active%20R%26D%20(WIP)-f59e0b)](#known-gaps)
[![License: MIT](https://img.shields.io/badge/License-MIT-blue.svg)](LICENSE)

> **Status: Active Work-in-Progress (Rev B Software & Simulation Stack).** Designed, architected, and led by **Muhammad Zeeshan**. All benchmark numbers below are from the **C++17 physics simulator** (`sim/`); hardware bring-up on physical PCBs is ongoing (see [Known Gaps](#known-gaps)).

### Live Interactive Demos
- **[3D 8-Axis Workcell Simulator Replay (Three.js)](https://m-zeeshanbaitussalam.github.io/PROTEAN-8-Robotics/)**
- **[Interactive Rev B Software Architecture Guide](https://m-zeeshanbaitussalam.github.io/PROTEAN-8-Robotics/guide.html)**

<p align="center">
  <a href="https://m-zeeshanbaitussalam.github.io/PROTEAN-8-Robotics/">
    <img src="docs/plots/workcell_3d.gif" alt="PROTEAN-8 live 3D Three.js workcell replay" width="90%" />
  </a>
</p>
<p align="center">
  <img src="docs/plots/demo_preview.gif" alt="Simulated 8-axis demo preview" width="48%" />
  <img src="docs/plots/demo_axes.png" alt="Simulated 8-axis following error and current" width="48%" />
</p>
<p align="center">
  <img src="docs/plots/j2_bench.png" alt="Simulated J2 shoulder bench study" width="88%" />
</p>

## Additional Hardware Bench Assets Included
- [hardware-tests/encoder_angle_display_v2/Encoder_Angle_Display_v2.ino](hardware-tests/encoder_angle_display_v2/Encoder_Angle_Display_v2.ino) — Arduino UNO EC12 quadrature encoder tester with 3-digit 7-segment display & serial trace commands
- [docs/results/](docs/results/) — `demo_report.txt`, `j2_bench_report.txt`, `jmc_point.csv`, `motor_check.csv`, and `task_joint_map.csv`

---

Software for the Rev B Mini workcell from the teammate's CAD package
(`PROTEAN-8_MTM_Mini_RevB_CAD.zip`): a six-axis arm (J1-J6) and a two-axis
tilt/turn bed (B, C), each axis a custom 48 V BLDC motor on a cycloid
cartridge with its own drive board, all on one CAN bus to a cell controller,
which a PC drives over USB.

```
 PC (Python, host/)                       ── USB serial 921600 ──┐
   kinematics, planning, demo program                             │
                                                                  ▼
 Cell controller (STM32H743, cell-firmware/)      8-axis point buffer, safety,
   ── CAN 1 Mbit/s: CMD x 8 + SYNC every 4 ms ──  homing, faults, gripper
        │        │        │        │        │        │        │        │
      J1 M     J2 H     J3 M     J4 S     J5 S     J6 W      B M      C W
 Joint drive boards (STM32G474 + DRV8353S, joint-firmware/): FOC current loop
 20 kHz, speed 10 kHz, dual-encoder position loop 1 kHz, calibration, protection
```

Everything except the two `port/` folders is plain C++17 or Python and runs
on a PC. The **simulator** (`sim/`) runs the *same* controller and drive code
against motor, gearbox, sensor and gravity models, so most bugs can be found
before any board exists.

## What is in here

| Folder | What |
| --- | --- |
| `joint-firmware/core` | Joint drive: FOC (Clarke/Park, SVPWM, PI with anti-windup), Hall sin/cos motor angle with PLL, BiSS-C output encoder, dual-loop position control, 13 s self-calibration, current / temperature / bus / following / twist protection, CAN protocol, parameters in flash with CRC, DRV8353S set-up words. |
| `joint-firmware/port/stm32g4` | Board glue (TIM1 PWM, ADC injected sampling, FDCAN, SPI for the gate driver and encoder, flash) + CubeMX settings and first power-up steps. |
| `cell-firmware/core` | Cell controller: 8-axis trajectory buffer, HOME / ENABLE / DISABLE, limits and step checks, e-stop, drive faults, CAN timeout, PC timeout, underrun, gripper. |
| `cell-firmware/port/stm32h7` | Board glue for a Nucleo-H743ZI2 + CubeMX settings. |
| `common/joint_can.hpp` | The CAN protocol between cell and joints (one header, used by both). |
| `sim/` | Plant models and the simulators: `cell_sim` (whole workcell, real-time or batch) and `j2_bench` (the J2 guide's bench steps on the model). |
| `host/arm` | Kinematics from the CAD frames (forward, closed-form inverse with all 8 branches, Jacobian, bed frames), trajectory planning (joint, straight-line, and coordinated arm + bed moves that keep the tool fixed on the turning part), the demo program, the PC protocol and link. |
| `host/examples` | `run_demo.py` (simulator or real cell), `joint_bench.py` (one joint board over a USB-CAN adapter), `export_program.py`, `make_viewer_data.py`, `plot_runs.py`. |
| `docs/` (`viewer`) | 3D preview: the CAD bodies replaying a simulator log in the browser. |
| `docs/plots`, `docs/results` | Plots and text reports of the demo run and the J2 bench study. |
| `tools/` | `check_ports.sh` compile-checks both board ports against a HAL stub; `export_bodies.py` re-makes the viewer meshes from the CAD's `model.py` when the CAD changes. |

## Quick start (PC)

Linux, or Windows with WSL (Ubuntu). Needs `cmake`, `g++` and Python 3.10+.

```sh
cmake -S . -B build && cmake --build build -j
./build/joint_tests          # 175 checks: FOC maths, calibration, loops, faults, CAN, BiSS, flash CRC
./build/cell_tests           # 69 checks on the full simulated workcell
./build/j2_bench build/bench # J2 calibration, current step, 1 kg / 2 kg lift

cd host
python -m venv .venv && . .venv/bin/activate && pip install -r requirements.txt
python -m pytest -q          # 19 tests: CAD kinematics, planning, protocol, live simulator link
python examples/run_demo.py  # the demo on the real-time simulator, exactly as on the real cell

# the batch run that feeds the plots and the 3D preview
python examples/export_program.py ../build/demo.csv
../build/cell_sim --run ../build/demo.csv --log ../build/demo_log.csv
python examples/plot_runs.py ../build/demo_log.csv ../build/bench ../docs/plots
python examples/make_viewer_data.py ../build/demo_log.csv ../docs/motion.json
cd ../docs && python -m http.server   # open http://localhost:8000 (needs internet for three.js)
```

## Results on the simulator

**Demo program** (44.8 s): pick a 30 mm part at the platter edge, place it at
the centre, tilt the bed 20° towards the arm and turn it 90° while the tool
keeps station 50 mm above the part, trace a 50 mm circle while C turns back,
return to ready. Finished with no faults.

| Axis | J1 | J2 | J3 | J4 | J5 | J6 | B | C |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| Worst following (°) | 0.065 | 0.076 | 0.135 | 0.049 | 0.063 | 0.098 | 0.057 | 0.095 |
| Peak motor current (A) | 1.4 | 8.5 | 7.3 | 0.7 | 1.0 | 0.4 | 1.4 | 1.4 |

CAN load 57 % of 1 Mbit/s. Winding temperature rise under 1 °C.

**J2 bench study:** calibration finds the commutation offset within 0.6° and
the Hall offsets within 2 counts; the 10 A current step reaches 97 % in
about 0.4 ms; lifting 40° in 2 s with a 2 kg payload lags at most 0.22° and needs
13.5 A peak (1.9 N·m at the motor), against a 28 A short-time limit.

What the model does **not** include, so the real numbers will be worse:
gearbox efficiency loss and torque ripple (the cycloid is modelled as ideal
apart from backlash, stiffness and friction), cogging, cable drag, real
encoder noise beyond a simple model, and the motor constants, which are
design estimates until measured.

## Bring-up order on the real hardware

1. **Each joint board alone** (`joint-firmware/port/stm32g4/README.md`):
   current-limited supply, gate driver check, node number, calibration with
   the arm supported, save, measure R / L / Kt and write them, current steps.
   Use `host/examples/joint_bench.py` with a USB-CAN adapter.
2. **J2 on the bench** with the cell controller (`ControllerOptions{0x02}`),
   following the J2 guide: supported, then 1 kg, then 2 kg. Compare with
   `docs/plots/j2_bench.png`.
3. **All eight axes**, arm on its stand: HOME, check the angles, ENABLE,
   small moves, then `run_demo.py --port ...`.

## Safety: Rev B has no brakes

The CAD carries only a mass allowance for brakes. So the firmware never lets
go of a gravity-loaded axis by itself: on any fault the healthy drives
**hold** position with their bridges on, a drive that stops hearing the cell
holds on its own after 20 ms, and only an explicit DISABLE switches the
bridges off. When the bridges are off J2 and J3 fall.

* Keep the arm on a stand for every first test and before DISABLE.
* Wire the e-stop to the controller input (normally closed). Whether the
  e-stop should also cut the 48 V is a design decision for the team: cutting
  it stops everything but drops the arm; not cutting it relies on the drives
  holding. Until brakes exist, a stand or a hard stop the arm can rest on is
  the safest answer.

## CAN protocol (common/joint_can.hpp)

Classic CAN, 1 Mbit/s, 11-bit IDs, node 1..8 = J1..J6, B, C.

| ID | Direction | When | Content |
| --- | --- | --- | --- |
| 0x100 + node | cell → joint | every 4 ms | CMD: target (µrad), velocity feed-forward (mrad/s), torque feed-forward, control (off / run / hold / clear), sequence |
| 0x080 | cell → all | after the 8 CMDs | SYNC: every drive latches its CMD now |
| 0x180 + node | joint → cell | every SYNC | STATUS: output angle, motor current, state, flags, sequence echo |
| 0x200 + node | joint → cell | every 5th SYNC | TELEM: fault bits, bus voltage, temperatures, twist |
| 0x280 + node / 0x300 + node | both | on request | PARAM read / write / save / calibrate, and the reply |

## Parts for the electronics in Pakistan

The PC side and the bench tools use parts that local shops (Hall Road in
Lahore, Saddar in Karachi, and online electronics stores) usually stock:
STM32 Nucleo boards, SN65HVD230 / TJA1050 CAN transceiver modules, USB-CAN
adapters (CANable / candleLight type, for `joint_bench.py`), PC817 opto
modules, relays, 24 V and 48 V SMPS units, and hobby servos for the gripper.
Check stock and prices locally before ordering.

The joint drive boards themselves are custom PCBs: the STM32G474, DRV8353S,
MOSFETs, shunts and DRV5055 Hall sensors are normally imported (PCB
assembly services abroad, or distributors that ship to Pakistan). The output
absolute encoders (AksIM-2 class) are imports with lead time. Order those
first.

## Known gaps

* The board ports have only been compile-checked against a HAL stub
  (`sh tools/check_ports.sh`). No ARM build has run here and nothing has run on
  a board.
* DRV8353S register fields and the BiSS-C frame layout must be checked
  against the data sheets of the parts actually bought.
* Motor R, L and Kt are estimates from the design data until measured.
* The Rev B Mini (0.42 m reach, custom BLDC + cycloid) is a different machine
  from the MMTCRA specification from the kickoff (1.3 m, AC servos). This
  software follows the Rev B CAD; which one goes ahead is the team's decision.


---

## Author & License
Authored by **Muhammad Zeeshan** ([GitHub](https://github.com/m-zeeshanbaitussalam)) · [MIT License](LICENSE)
