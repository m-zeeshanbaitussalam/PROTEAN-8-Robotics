"""Turn a simulator log into viewer/motion.json for the 3D preview.

    python examples/export_program.py ../build/demo.csv
    ../build/cell_sim --run ../build/demo.csv --log ../build/demo_log.csv
    python examples/make_viewer_data.py ../build/demo_log.csv ../viewer/motion.json

The viewer then replays what the simulated motors actually did (not the plan),
with the step names from the plan.
"""
import json
import os
import sys

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))
from arm import kinematics as kin  # noqa: E402
from arm import program  # noqa: E402


def main(log_path, out_path, every=5):
    d = np.genfromtxt(log_path, delimiter=",", names=True)
    started = np.argmax(d["state"] >= 3)  # READY: streaming starts here
    d = d[started:]
    t = d["t"] - d["t"][0]
    q = np.column_stack([d[f"q{j}"] for j in range(1, 9)])
    cmd = np.column_stack([d[f"cmd{j}"] for j in range(1, 9)])
    iq = np.column_stack([d[f"iq{j}"] for j in range(1, 9)])

    plan = program.demo_program()
    # Map the plan's step labels onto log time. The log runs behind the plan
    # by the waits at each gripper change (the PC lets the arm arrive first).
    g = d["grip"].astype(int)
    changes = [k for k in range(1, len(g)) if g[k] != g[k - 1]]
    grip_events = []
    state = 0
    for i, e in plan.events:
        new = 1 if e == "close" else 0
        if new != state:
            grip_events.append(i)
            state = new
    offsets = [(plan.t[i], t[k] - plan.t[i]) for i, k in zip(grip_events, changes)]
    labels = []
    for i, text in plan.labels:
        off = 0.0
        for pt, o in offsets:
            if plan.t[i] >= pt:
                off = o
        k = int(np.clip(np.searchsorted(t, plan.t[i] + off), 0, len(t) - 1))
        labels.append((k, text))

    idx = np.arange(0, len(t), every)
    tcp = np.array([kin.forward(q[i, :6])[:3, 3] for i in idx])
    out = {
        "dt": float(t[every] - t[0]),
        "t": np.round(t[idx], 3).tolist(),
        "q": np.round(q[idx], 5).tolist(),
        "grip": d["grip"][idx].astype(int).tolist(),
        "tcp": np.round(tcp, 4).tolist(),
        "follow_deg": np.round(np.degrees(np.abs(cmd[idx] - q[idx])), 3).tolist(),
        "iq": np.round(iq[idx], 2).tolist(),
        "labels": [[float(np.round(t[k], 3)), s] for k, s in labels],
        "axes": {
            "arm_points": kin.ARM_POINTS.tolist(),
            "arm_dirs": kin.ARM_AXES.tolist(),
            "bed_points": kin.BED_POINTS.tolist(),
            "bed_dirs": kin.BED_AXES.tolist(),
            "flange0": kin.FLANGE0.tolist(),
            "tool_length": kin.DEFAULT_TOOL.length,
            "platter0": kin.PLATTER0.tolist(),
        },
        "names": list(kin.AXIS_NAMES),
        "limits_deg": kin.LIMITS_DEG.tolist(),
        "summary": {
            "max_follow_deg": np.round(np.degrees(np.abs(cmd - q).max(axis=0)), 3).tolist(),
            "peak_iq": np.round(np.abs(iq).max(axis=0), 1).tolist(),
            "duration": float(np.round(t[-1], 1)),
        },
        "part": {"pick": [0.085, 0.0], "place": [0.0, 0.0], "size": [0.03, 0.03, 0.02]},
    }
    with open(out_path, "w") as f:
        json.dump(out, f, separators=(",", ":"))
    print(f"wrote {out_path}: {len(idx)} frames, {t[-1]:.1f} s")


if __name__ == "__main__":
    main(sys.argv[1], sys.argv[2])
