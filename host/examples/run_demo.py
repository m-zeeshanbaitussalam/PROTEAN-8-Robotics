"""Run the Rev B demo program on the real-time simulator or on the real cell.

    python examples/run_demo.py                      # simulator (build/cell_sim)
    python examples/run_demo.py --port /dev/ttyACM0  # the STM32H7 cell controller (COM5 on Windows)

Same steps either way: HOME (read the absolute encoders), check the pose,
ENABLE, move to the program's start pose, stream the program, report.
On the real arm keep a hand on the e-stop and the arm on its stand for the
first runs: Rev B has no brakes.
"""
import argparse
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from arm import kinematics as kin  # noqa: E402
from arm import program  # noqa: E402
from arm import trajectory as tr  # noqa: E402
from arm.link import ArmLink  # noqa: E402

SIM = os.path.join(os.path.dirname(__file__), "..", "..", "build", "cell_sim")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", help="serial port of the cell controller; default: the simulator")
    a = ap.parse_args()
    link = ArmLink.serial(a.port) if a.port else ArmLink.simulator(os.path.abspath(SIM))
    try:
        link.home()
        q = np.array(link.status.measured)
        print("homed at (deg):", " ".join(f"{n} {v:7.2f}" for n, v in zip(kin.AXIS_NAMES, np.degrees(q))))
        if a.port and input("Does that match the arm? Type yes to enable: ").strip() != "yes":
            return
        link.enable()
        prog = program.demo_program()
        link.run(tr.joint_move(np.array(link.status.measured), prog.q[0]))
        worst = np.zeros(8)

        def watch(s):
            worst[:] = np.maximum(worst, np.abs(np.array(s.commanded) - np.array(s.measured)))

        link.run(prog, on_status=watch)
        s = link.status
        print(f"done: state {s.state.name}, faults {s.faults!r}")
        print("worst following (deg):", " ".join(f"{n} {v:.3f}" for n, v in zip(kin.AXIS_NAMES, np.degrees(worst))))
    finally:
        link.close()


if __name__ == "__main__":
    main()
