"""Motion planning for all eight axes, sampled every DT = 4 ms.

Three kinds of move:

* joint_move     every axis (arm and bed) moves together, quintic timing
* linear_move    the tool goes in a straight line in the world, bed holds still
* platter_move   the tool goes in a straight line *on the platter* while the bed
                 tilts and turns at the same time; this is the coordinated
                 8-axis move a positioner is for (IK at every 4 ms sample)

The planner slows a move down if any axis would exceed its speed limit, so
every Trajectory it returns is safe to stream to the cell controller.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from math import pi, sqrt

import numpy as np

from . import kinematics as kin

DT = 0.004  # s, must match kCycleMs in cell-firmware/core/config.hpp
N = kin.N_AXES

# Start at 70 % of the sizing speeds; raise after the bench tests.
DEFAULT_VMAX = 0.7 * kin.VMAX
DEFAULT_AMAX = 0.7 * kin.AMAX

_QUINTIC_VPEAK = 1.875
_QUINTIC_APEAK = 5.7735


def _quintic(tau):
    return tau**3 * (10 - 15 * tau + 6 * tau**2)


@dataclass
class Trajectory:
    """Axis positions q[i] (rad, 8 per row) at times t[i] (s), plus gripper events."""

    t: np.ndarray
    q: np.ndarray
    events: list = field(default_factory=list)  # (sample index, "open"/"close")
    labels: list = field(default_factory=list)  # (sample index, text) for the viewer

    @property
    def duration(self) -> float:
        return float(self.t[-1]) if len(self.t) else 0.0

    def then(self, other: "Trajectory") -> "Trajectory":
        if len(self.q) == 0:
            return other
        if not np.allclose(self.q[-1], other.q[0], atol=1e-6):
            raise ValueError("moves do not join: the next move must start where this one ends")
        off = len(self.q) - 1
        return Trajectory(
            np.concatenate([self.t, self.t[-1] + other.t[1:]]),
            np.vstack([self.q, other.q[1:]]),
            self.events + [(i + off, e) for i, e in other.events],
            self.labels + [(i + off, e) for i, e in other.labels],
        )

    def with_event(self, name: str) -> "Trajectory":
        return Trajectory(self.t, self.q, self.events + [(len(self.q) - 1, name)], self.labels)

    def label(self, text: str) -> "Trajectory":
        return Trajectory(self.t, self.q, self.events, self.labels + [(0, text)])

    def velocity(self) -> np.ndarray:
        return np.gradient(self.q, DT, axis=0) if len(self.q) > 1 else np.zeros_like(self.q)

    def check_limits(self, vmax=kin.VMAX):
        for i, q in enumerate(self.q):
            if not kin.within_limits(q):
                raise ValueError(f"point {i} is outside the joint limits: {np.degrees(q).round(1)}")
        if len(self.q) > 1:
            v = np.abs(np.diff(self.q, axis=0)) / DT
            worst = (v / vmax).max()
            if worst > 1.0 + 1e-6:
                j = int(np.argmax((v / vmax).max(axis=0)))
                raise ValueError(f"{kin.AXIS_NAMES[j]} speed is {worst:.2f} times its limit")


def hold(q, seconds: float) -> Trajectory:
    n = max(1, int(round(seconds / DT)))
    q = np.asarray(q, float)
    return Trajectory(np.arange(n + 1) * DT, np.tile(q, (n + 1, 1)))


def joint_move(q0, q1, vmax=DEFAULT_VMAX, amax=DEFAULT_AMAX) -> Trajectory:
    """All axes start and stop together."""
    q0 = np.asarray(q0, float)
    q1 = np.asarray(q1, float)
    dist = np.abs(q1 - q0)
    if dist.max() < 1e-12:
        return Trajectory(np.array([0.0]), q0[None, :])
    duration = max((_QUINTIC_VPEAK * dist / vmax).max(), np.sqrt(_QUINTIC_APEAK * dist / amax).max(), DT)
    n = int(np.ceil(duration / DT))
    t = np.arange(n + 1) * DT
    s = _quintic(t / t[-1])
    return Trajectory(t, q0 + s[:, None] * (q1 - q0))


def _slerp(R0, R1, s):
    Rrel = R0.T @ R1
    angle = np.arccos(np.clip((np.trace(Rrel) - 1) / 2, -1.0, 1.0))
    if angle < 1e-9:
        return R0.copy()
    if abs(angle - pi) < 1e-6:
        axis = np.sqrt(np.clip((np.diag(Rrel) + 1) / 2, 0, None))
        axis /= np.linalg.norm(axis)
    else:
        axis = np.array([Rrel[2, 1] - Rrel[1, 2], Rrel[0, 2] - Rrel[2, 0], Rrel[1, 0] - Rrel[0, 1]])
        axis /= 2 * np.sin(angle)
    return R0 @ kin.rot(axis, angle * s)


def _interp_pose(T0, T1, s):
    T = np.eye(4)
    T[:3, 3] = T0[:3, 3] + s * (T1[:3, 3] - T0[:3, 3])
    T[:3, :3] = _slerp(T0[:3, :3], T1[:3, :3], s)
    return T


def _turn(T0, T1):
    Rrel = T0[:3, :3].T @ T1[:3, :3]
    return float(np.arccos(np.clip((np.trace(Rrel) - 1) / 2, -1.0, 1.0)))


def _sampled(q0, path, effective, speed, accel, vmax, tool):
    """Sample path(s) -> (arm pose in world, bed angles) and solve IK; stretch if too fast."""
    duration = max(_QUINTIC_VPEAK * effective / speed, sqrt(_QUINTIC_APEAK * effective / accel), DT)
    for _ in range(8):
        n = int(np.ceil(duration / DT))
        t = np.arange(n + 1) * DT
        s = _quintic(t / t[-1])
        q = np.empty((n + 1, N))
        prev = np.asarray(q0, float)
        for i, si in enumerate(s):
            pose, qb = path(si)
            qa = kin.track(pose, prev[: kin.N_ARM], tool)
            prev = np.r_[qa, qb]
            q[i] = prev
        q[0] = q0  # identical up to rounding; keeps then() exact
        ratio = (np.abs(np.diff(q, axis=0)) / DT / vmax).max() if n else 0.0
        if ratio <= 1.0:
            return Trajectory(t, q)
        duration *= ratio * 1.05
    raise ValueError("move needs an axis faster than its limit (near a singularity?)")


def linear_move(q0, pose1, speed=0.08, accel=0.4, vmax=DEFAULT_VMAX, tool: kin.Tool = kin.DEFAULT_TOOL):
    """Tool in a straight world line to pose1; the bed holds still."""
    q0 = np.asarray(q0, float)
    T0 = kin.forward(q0[: kin.N_ARM], tool)
    qb = q0[kin.N_ARM :]
    eff = max(float(np.linalg.norm(pose1[:3, 3] - T0[:3, 3])), 0.2 * _turn(T0, pose1), 1e-6)
    return _sampled(q0, lambda s: (_interp_pose(T0, pose1, s), qb), eff, speed, accel, vmax, tool)


def platter_move(
    q0, target_on_platter, bed1=None, speed=0.06, accel=0.3, vmax=DEFAULT_VMAX, tool: kin.Tool = kin.DEFAULT_TOOL
):
    """Coordinated move: the tool goes in a straight line *relative to the platter*
    to target_on_platter (a 4x4 pose in the platter frame), while the bed goes
    from its present angles to bed1 = (B, C). With bed1 = None the bed holds.
    """
    q0 = np.asarray(q0, float)
    qb0 = q0[kin.N_ARM :]
    qb1 = qb0 if bed1 is None else np.asarray(bed1, float)
    X0 = np.linalg.inv(kin.platter(qb0)) @ kin.forward(q0[: kin.N_ARM], tool)

    def path(s):
        qb = qb0 + s * (qb1 - qb0)
        return kin.platter(qb) @ _interp_pose(X0, target_on_platter, s), qb

    # time the move by tool travel on the platter and by the bed's own motion
    eff = max(
        float(np.linalg.norm(target_on_platter[:3, 3] - X0[:3, 3])),
        0.2 * _turn(X0, target_on_platter),
        0.15 * float(np.abs(qb1 - qb0).max()),
        1e-6,
    )
    return _sampled(q0, path, eff, speed, accel, vmax, tool)


def platter_path(q0, points_on_platter, bed_path, seconds, vmax=DEFAULT_VMAX, tool: kin.Tool = kin.DEFAULT_TOOL):
    """Follow a sampled path on the platter while the bed follows bed_path.

    points_on_platter(s) -> 4x4 tool pose in the platter frame, bed_path(s) -> (B, C),
    s from 0 to 1 with quintic timing over `seconds` (stretched if too fast).
    Used for tracing a contour on a part that the bed is turning and tilting.
    """
    q0 = np.asarray(q0, float)

    def path(s):
        qb = np.asarray(bed_path(s), float)
        return kin.platter(qb) @ points_on_platter(s), qb

    eff = seconds / _QUINTIC_VPEAK  # with speed=1 the duration is exactly `seconds`
    return _sampled(q0, path, eff, 1.0, 1e9, vmax, tool)
