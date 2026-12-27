"""Plots of a workcell simulator run and the J2 bench study.

    python examples/plot_runs.py ../build/demo_log.csv ../build/bench ../docs/plots
"""
import os
import sys

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

NAMES = ["J1", "J2", "J3", "J4", "J5", "J6", "B", "C"]
COLORS = ["#2a6fb0", "#c2541b", "#2f7d4f", "#8a4fb5", "#b0892a", "#2a9aa0", "#c23b6a", "#6b6a64"]
plt.rcParams.update({"font.size": 9, "axes.spines.top": False, "axes.spines.right": False,
                     "axes.grid": True, "grid.alpha": 0.25, "figure.dpi": 150})


def workcell(log, out):
    d = np.genfromtxt(log, delimiter=",", names=True)
    d = d[np.argmax(d["state"] >= 3):]
    t = d["t"] - d["t"][0]
    fig, ax = plt.subplots(4, 1, figsize=(9, 9.5), sharex=True)
    for j, n in enumerate(NAMES):
        k = j + 1
        ax[0].plot(t, np.degrees(d[f"q{k}"]), color=COLORS[j], lw=1.2, label=n)
        ax[1].plot(t, np.degrees(d[f"cmd{k}"] - d[f"q{k}"]), color=COLORS[j], lw=0.8)
        ax[2].plot(t, d[f"iq{k}"], color=COLORS[j], lw=0.8)
        ax[3].plot(t, d[f"temp{k}"], color=COLORS[j], lw=1.0)
    ax[0].set_ylabel("angle (deg)")
    ax[0].legend(ncol=8, loc="upper center", bbox_to_anchor=(0.5, 1.22), frameon=False)
    ax[1].set_ylabel("following error (deg)")
    ax[2].set_ylabel("motor current iq (A)")
    ax[3].set_ylabel("winding (°C)")
    ax[3].set_xlabel("time since READY (s)")
    g = d["grip"]
    for a in ax:
        a.fill_between(t, 0, 1, where=g > 0.5, transform=a.get_xaxis_transform(), color="#c2541b", alpha=0.07, lw=0)
    fig.suptitle("Demo program on the simulated workcell (shaded: gripper closed)", y=0.995)
    fig.tight_layout()
    fig.savefig(os.path.join(out, "demo_axes.png"))
    plt.close(fig)


def bench(bdir, out):
    fig, ax = plt.subplots(2, 2, figsize=(10, 6.5))
    c = np.genfromtxt(os.path.join(bdir, "j2_calibration.csv"), delimiter=",", names=True)
    ax[0, 0].plot(c["t"], c["hall_cos"], lw=0.7, label="Hall cos")
    ax[0, 0].plot(c["t"], c["hall_sin"], lw=0.7, label="Hall sin")
    ax[0, 0].set(title="Calibration sweep: raw Hall counts", xlabel="s", ylabel="ADC counts")
    ax[0, 0].set_ylim(top=ax[0, 0].get_ylim()[1] + 250)
    ax[0, 0].legend(frameon=False, ncol=2, loc="upper center")
    s = np.genfromtxt(os.path.join(bdir, "j2_current_step.csv"), delimiter=",", names=True)
    ax[0, 1].plot(s["t_us"] / 1000, s["iq_ref"], "--", color="#6b6a64", label="reference")
    ax[0, 1].plot(s["t_us"] / 1000, s["iq"], color="#c2541b", label="iq")
    ax[0, 1].plot(s["t_us"] / 1000, s["id"], color="#2a6fb0", label="id")
    ax[0, 1].set(title="Current loop step, 0 to 10 A", xlabel="ms", ylabel="A")
    ax[0, 1].legend(frameon=False)
    for kg, col in ((1, "#2a6fb0"), (2, "#c2541b")):
        m = np.genfromtxt(os.path.join(bdir, f"j2_move_{kg}kg.csv"), delimiter=",", names=True)
        ax[1, 0].plot(m["t"], m["target_deg"] - m["output_deg"], color=col, lw=0.9, label=f"{kg} kg")
        ax[1, 1].plot(m["t"], m["iq"], color=col, lw=0.9, label=f"{kg} kg")
    ax[1, 0].set(title="40° lift and return: following error", xlabel="s", ylabel="deg")
    ax[1, 1].set(title="40° lift and return: motor current", xlabel="s", ylabel="A")
    ax[1, 0].legend(frameon=False)
    ax[1, 1].legend(frameon=False)
    fig.suptitle("J2 shoulder, simulated bench study")
    fig.tight_layout()
    fig.savefig(os.path.join(out, "j2_bench.png"))
    plt.close(fig)


if __name__ == "__main__":
    log, bdir, out = sys.argv[1:4]
    os.makedirs(out, exist_ok=True)
    workcell(log, out)
    bench(bdir, out)
    print("wrote", out)
