"""Plan the demo program (or your own) and write it as CSV for the simulator.

    python examples/export_program.py demo.csv
    ../build/cell_sim --run demo.csv --log demo_log.csv
"""
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from arm import program  # noqa: E402


def write_csv(traj, path):
    grip = np.zeros(len(traj.q), dtype=int)
    state = 0
    events = dict(traj.events)
    for i in range(len(traj.q)):
        if i in events:
            state = 1 if events[i] == "close" else 0
        grip[i] = state
    # an event at index i applies after point i is reached: shift by one so
    # the gripper changes before the next move starts
    grip = np.r_[grip[0], grip[:-1]]
    with open(path, "w") as f:
        f.write("t,q1,q2,q3,q4,q5,q6,q7,q8,grip\n")
        for t, q, g in zip(traj.t, traj.q, grip):
            f.write(f"{t:.3f}," + ",".join(f"{v:.7f}" for v in q) + f",{g}\n")


if __name__ == "__main__":
    out = sys.argv[1] if len(sys.argv) > 1 else "demo.csv"
    traj = program.demo_program()
    write_csv(traj, out)
    print(f"wrote {out}: {len(traj.q)} points, {traj.duration:.1f} s")
