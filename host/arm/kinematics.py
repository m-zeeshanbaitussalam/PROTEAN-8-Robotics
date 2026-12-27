"""Kinematics of the PROTEAN-8 MTM Mini Rev B workcell: six-axis arm + two-axis bed.

All geometry comes from the teammate's CAD (04_Engineering/Axis_frames.csv and
analysis.json, mechanical revision B, 26 Nov 2026). Nothing here is a guess
except the tool length, which depends on the gripper you fit.

Conventions
-----------
* Units: metres and radians. World frame = the CAD workcell datum: origin on the
  arm pedestal axis at the top of the 12 mm common plate, +X towards the bed,
  +Z up. The bed centre is at X = +0.300 m.
* Zero pose = the CAD pose: upper arm leaning forward, forearm horizontal along
  +X, tool face pointing straight down over the bed (see the README picture).
* Each joint turns about its CAD axis, positive by the right-hand rule about the
  "Positive rotation axis vector" column of Axis_frames.csv. Written as a
  product of exponentials, so no Denavit-Hartenberg conversion is needed.
* Axis order everywhere (firmware too): J1..J6, then B (bed tilt), C (bed turn).
"""

from __future__ import annotations

from dataclasses import dataclass, field
from math import atan2, cos, pi, sin, sqrt

import numpy as np

N_ARM = 6
N_AXES = 8
AXIS_NAMES = ("J1", "J2", "J3", "J4", "J5", "J6", "B", "C")

# ---- CAD data (mm in the CAD, converted to m) -------------------------------
# point on the axis (rear face centre), positive rotation axis, cartridge family
_ARM_AXES_MM = (
    ((0.0, 0.0, 26.0), (0, 0, 1), "M"),
    ((0.0, -52.7, 205.4), (0, 1, 0), "H"),
    ((80.0, 52.7, 387.4), (0, -1, 0), "M"),
    ((208.0, -8.7, 387.4), (1, 0, 0), "S"),
    ((349.4, -50.4, 387.4), (0, 1, 0), "S"),
    ((349.4, -8.7, 325.4), (0, 0, -1), "W"),
)
BED_ORIGIN_MM = (300.0, 0.0, 0.0)  # bed data in the CAD are local; shift by +300 mm in X
_BED_AXES_MM = (
    ((0.0, -258.4, 155.0), (0, 1, 0), "M"),  # B tilt
    ((0.0, 0.0, 71.6), (0, 0, 1), "W"),  # C turn
)
# Tool face (flange) pose at zero: 7 mm past the J6 output face, z pointing down.
_FLANGE0_MM = np.array(
    [[1.0, 0.0, 0.0, 349.4], [0.0, -1.0, 0.0, -8.7], [0.0, 0.0, -1.0, 241.0], [0.0, 0.0, 0.0, 1.0]]
)
# Top face of the 250 mm platter at zero (it sits on the B axis height, z = 155 mm).
_PLATTER0_MM = np.array([[1, 0, 0, 300.0], [0, 1, 0, 0.0], [0, 0, 1, 155.0], [0, 0, 0, 1]], dtype=float)

PLATTER_RADIUS = 0.125
GEAR_RATIO = {"H": 29, "M": 25, "S": 19, "W": 17}  # cycloid, output turns opposite to the motor
FAMILY = tuple(f for _, _, f in _ARM_AXES_MM) + tuple(f for _, _, f in _BED_AXES_MM)

# Limits from the CAD load/reach study (engineering.py Q_MIN/Q_MAX, bed +-30 / +-180).
LIMITS_DEG = np.array(
    [[-110, 110], [-80, 80], [-105, 105], [-105, 105], [-85, 85], [-155, 155], [-30, 30], [-180, 180]], float
)
LIMITS = np.radians(LIMITS_DEG)
# Axis speed and acceleration the motors were sized for (engineering.py SPEED/ACCEL).
VMAX = np.radians([30, 30, 40, 55, 55, 75, 20, 45])
AMAX = np.radians([60, 60, 90, 130, 130, 180, 40, 90])


def _unit(v):
    v = np.asarray(v, float)
    return v / np.linalg.norm(v)


ARM_POINTS = np.array([p for p, _, _ in _ARM_AXES_MM]) / 1000.0
ARM_AXES = np.array([_unit(a) for _, a, _ in _ARM_AXES_MM])
BED_POINTS = (np.array([p for p, _, _ in _BED_AXES_MM]) + BED_ORIGIN_MM) / 1000.0
BED_AXES = np.array([_unit(a) for _, a, _ in _BED_AXES_MM])
FLANGE0 = _FLANGE0_MM.copy()
FLANGE0[:3, 3] /= 1000.0
PLATTER0 = _PLATTER0_MM.copy()
PLATTER0[:3, 3] /= 1000.0

# Wrist centre (J4, J5, J6 axes meet here) and the planar arm lengths used by IK.
WRIST0 = np.array([0.3494, -0.0087, 0.3874])
SHOULDER = np.array([0.0, 0.0, 0.2054])  # J2 axis crosses the J1 axis here
ELBOW0 = np.array([0.080, 0.0, 0.3874])
LAT = WRIST0[1]  # -8.7 mm sideways offset of the wrist from the J1 plane
_L1 = float(np.hypot(*(ELBOW0 - SHOULDER)[[0, 2]]))  # 198.8 mm
_B1 = atan2(ELBOW0[2] - SHOULDER[2], ELBOW0[0] - SHOULDER[0])
_L2 = float(WRIST0[0] - ELBOW0[0])  # 269.4 mm


@dataclass(frozen=True)
class Tool:
    """Tool centre point (TCP) relative to the tool face: along the face normal."""

    length: float = 0.070  # the CAD bed-coverage study used a 70 mm tool
    lateral: float = 0.0

    def matrix(self) -> np.ndarray:
        T = np.eye(4)
        T[:3, 3] = [self.lateral, 0.0, self.length]
        return T


DEFAULT_TOOL = Tool()


# ---- small helpers ----------------------------------------------------------
def _skew(w):
    return np.array([[0, -w[2], w[1]], [w[2], 0, -w[0]], [-w[1], w[0], 0]])


def rot(axis, angle) -> np.ndarray:
    K = _skew(axis)
    return np.eye(3) + sin(angle) * K + (1 - cos(angle)) * K @ K


def screw(point, axis, angle) -> np.ndarray:
    """4x4 rigid motion: rotate by angle about the line through point along axis."""
    T = np.eye(4)
    R = rot(axis, angle)
    T[:3, :3] = R
    T[:3, 3] = point - R @ point
    return T


# ---- forward kinematics -----------------------------------------------------
def arm_body_poses(q) -> list[np.ndarray]:
    """World motion of each arm body (index 0 = fixed, 1..6 = after J1..J6).

    Multiply a point given in the zero pose by one of these to place it.
    """
    out = [np.eye(4)]
    for i in range(N_ARM):
        out.append(out[-1] @ screw(ARM_POINTS[i], ARM_AXES[i], q[i]))
    return out


def bed_body_poses(qb) -> list[np.ndarray]:
    """World motion of each bed body (0 = fixed, 1 = after B, 2 = after C)."""
    out = [np.eye(4)]
    for i in range(2):
        out.append(out[-1] @ screw(BED_POINTS[i], BED_AXES[i], qb[i]))
    return out


def flange(q) -> np.ndarray:
    """Pose of the tool face (4 x M4 on 56 mm) in the world."""
    return arm_body_poses(q)[-1] @ FLANGE0


def forward(q, tool: Tool = DEFAULT_TOOL) -> np.ndarray:
    """Pose of the tool centre point in the world."""
    return flange(q) @ tool.matrix()


def platter(qb) -> np.ndarray:
    """Pose of the platter top-centre frame in the world, for bed angles (B, C)."""
    return bed_body_poses(qb)[-1] @ PLATTER0


def jacobian(q, tool: Tool = DEFAULT_TOOL) -> np.ndarray:
    """6x6 geometric Jacobian of the TCP: rows vx, vy, vz, wx, wy, wz."""
    poses = arm_body_poses(q)
    p = forward(q, tool)[:3, 3]
    J = np.zeros((6, N_ARM))
    for i in range(N_ARM):
        w = poses[i][:3, :3] @ ARM_AXES[i]
        o = poses[i][:3, :3] @ ARM_POINTS[i] + poses[i][:3, 3]
        J[:3, i] = np.cross(w, p - o)
        J[3:, i] = w
    return J


def within_limits(q, tol: float = 1e-9) -> bool:
    q = np.asarray(q, float)
    lim = LIMITS[: len(q)]
    return bool(np.all(q >= lim[:, 0] - tol) and np.all(q <= lim[:, 1] + tol))


# ---- inverse kinematics -----------------------------------------------------
class IKError(ValueError):
    pass


def _wrap(a):
    return (a + pi) % (2 * pi) - pi


def _wrist_angles(W):
    """W = Rx(q4) Ry(q5) Rz(-q6). Returns both (q4, q5, q6) branches."""
    s5 = float(np.clip(W[0, 2], -1.0, 1.0))
    out = []
    for c5 in (sqrt(max(0.0, 1 - s5 * s5)), -sqrt(max(0.0, 1 - s5 * s5))):
        q5 = atan2(s5, c5)
        if abs(c5) < 1e-9:  # J4 and J6 in line: keep J4 where it is (set later)
            q4 = 0.0
            q6 = -atan2(W[1, 0], W[1, 1])
        else:
            q4 = atan2(-W[1, 2] / c5, W[2, 2] / c5)
            q6 = -atan2(-W[0, 1] / c5, W[0, 0] / c5)
        out.append((q4, q5, q6))
    return out


_WC_IN_FLANGE = np.linalg.inv(FLANGE0) @ np.r_[WRIST0, 1.0]


def _closed_form(pose, tool: Tool):
    """All closed-form branches (up to 8), unrefined, limits not checked."""
    target_flange = pose @ np.linalg.inv(tool.matrix())
    R = target_flange[:3, :3]
    c = (target_flange @ _WC_IN_FLANGE)[:3]  # wrist centre
    sols = []
    r2 = c[0] ** 2 + c[1] ** 2 - LAT**2
    if r2 < 0:
        return sols
    for rho in (sqrt(r2), -sqrt(r2)):
        q1 = atan2(c[1], c[0]) - atan2(LAT, rho)
        u, v = rho, c[2] - SHOULDER[2]
        cd = (u * u + v * v - _L1**2 - _L2**2) / (2 * _L1 * _L2)
        if abs(cd) > 1.0:
            continue
        for sd in (sqrt(1 - cd * cd), -sqrt(1 - cd * cd)):
            d = atan2(sd, cd)
            th1 = atan2(v, u) - atan2(_L2 * sin(d), _L1 + _L2 * cos(d))
            q2 = _B1 - th1
            q3 = d + _B1
            # J2 turns about +y and J3 about -y, so R03 = Rz(q1) Ry(q2 - q3)
            R03 = rot([0, 0, 1], q1) @ rot([0, 1, 0], q2 - q3)
            W = R03.T @ R @ FLANGE0[:3, :3].T
            for q4, q5, q6 in _wrist_angles(W):
                sols.append(np.array([_wrap(x) for x in (q1, q2, q3, q4, q5, q6)]))
    return sols


def inverse_all(pose, tool: Tool = DEFAULT_TOOL) -> list[np.ndarray]:
    """Every closed-form solution (up to 8) inside the joint limits."""
    out = []
    for q in _closed_form(pose, tool):
        if within_limits(q) and np.linalg.norm(_pose_error(q, pose, tool)) < 1e-7:
            out.append(q)
    return out


def _pose_error(q, pose, tool):
    T = forward(q, tool)
    dp = pose[:3, 3] - T[:3, 3]
    Re = pose[:3, :3] @ T[:3, :3].T
    angle = np.arccos(np.clip((np.trace(Re) - 1) / 2, -1, 1))
    if angle < 1e-12:
        dw = np.zeros(3)
    else:
        dw = angle / (2 * sin(angle)) * np.array([Re[2, 1] - Re[1, 2], Re[0, 2] - Re[2, 0], Re[1, 0] - Re[0, 1]])
    return np.r_[dp, dw]


def refine(q, pose, tool: Tool = DEFAULT_TOOL, iters: int = 8):
    """Newton steps towards pose (used after calibration changes the geometry)."""
    q = np.array(q, float)
    for _ in range(iters):
        e = _pose_error(q, pose, tool)
        if np.linalg.norm(e[:3]) < 1e-9 and np.linalg.norm(e[3:]) < 1e-9:
            return q
        J = jacobian(q, tool)
        q = q + np.linalg.lstsq(J, e, rcond=None)[0]
    e = _pose_error(q, pose, tool)
    return q if np.linalg.norm(e[:3]) < 1e-6 and np.linalg.norm(e[3:]) < 1e-5 else None


def track(pose, q_prev, tool: Tool = DEFAULT_TOOL) -> np.ndarray:
    """IK for path following: the in-limit solution nearest the previous sample."""
    return inverse(pose, q_prev, tool)


def inverse(pose, q_near=None, tool: Tool = DEFAULT_TOOL) -> np.ndarray:
    """The solution closest to q_near (default: zero pose). Raises IKError."""
    sols = inverse_all(pose, tool)
    if not sols:
        raise IKError("pose out of reach or outside the joint limits")
    ref = np.zeros(N_ARM) if q_near is None else np.asarray(q_near, float)[:N_ARM]
    best = min(sols, key=lambda s: float(np.sum(((s - ref) * [1, 1, 1, 0.5, 0.5, 0.3]) ** 2)))
    # J6 can sit a full turn away if that is nearer and still inside its limits
    for k in (-1, 1):
        alt = best.copy()
        alt[5] += 2 * pi * k
        if within_limits(alt) and abs(alt[5] - ref[5]) < abs(best[5] - ref[5]):
            best = alt
    return best


# ---- poses ------------------------------------------------------------------
def tool_down_pose(x, y, z, yaw: float = 0.0) -> np.ndarray:
    """TCP at (x, y, z) pointing straight down, turned by yaw about vertical."""
    T = np.eye(4)
    T[:3, :3] = rot([0, 0, 1], yaw) @ FLANGE0[:3, :3]
    T[:3, 3] = [x, y, z]
    return T


def tool_pose_on_platter(qb, x, y, height, yaw: float = 0.0, tilt_follow: bool = True) -> np.ndarray:
    """TCP pose for a point (x, y) on the platter, `height` above its top face.

    With tilt_follow the tool stays square to the tilted platter (normal to its
    face); otherwise it points straight down in the world.
    """
    P = platter(qb)
    T = np.eye(4)
    T[:3, 3] = (P @ np.array([x, y, height, 1.0]))[:3]
    base = P[:3, :3] if tilt_follow else np.eye(3)
    T[:3, :3] = base @ rot([0, 0, 1], yaw) @ FLANGE0[:3, :3]
    return T


READY = np.radians([0.0, -14.8, -18.1, 0.0, -3.3, 0.0, 0.0, 0.0])  # over the platter centre, 15 mm up


@dataclass
class Workcell:
    """Both machines together: q has 8 entries, J1..J6 then B, C."""

    tool: Tool = field(default_factory=Tool)

    def tcp(self, q):
        return forward(q[:N_ARM], self.tool)

    def platter(self, q):
        return platter(q[N_ARM:])

    def tcp_in_platter(self, q):
        """Where the tool is, seen from the platter (what the part sees)."""
        return np.linalg.inv(self.platter(q)) @ self.tcp(q)
