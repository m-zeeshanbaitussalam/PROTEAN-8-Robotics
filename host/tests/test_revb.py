"""Run with:  cd host && python -m pytest -q

The last test starts the real-time workcell simulator (build/cell_sim) and is
skipped if it has not been built.
"""

import sys
from math import radians
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from arm import kinematics as kin  # noqa: E402
from arm import program  # noqa: E402
from arm import protocol as p  # noqa: E402
from arm import trajectory as tr  # noqa: E402

SIM = Path(__file__).resolve().parents[2] / "build" / "cell_sim"

# Five of the 25 solved poses from the CAD study (04_Engineering/analysis.json "IK"):
# target TCP (mm) with the 70 mm tool pointing down, and the CAD's joint angles (deg).
CAD_IK = [
    ((300.0, 0.0, 170.0), (1.6618, -14.7828, -18.0574, 0.0, -3.2745, 1.6618)),
    ((362.5, 0.0, 170.0), (1.3752, 4.1783, 5.3082, 0.0, 1.1299, 1.3752)),
    ((354.1266, 31.25, 170.0), (6.4453, 1.9038, 2.2777, 0.0, 0.3739, 6.4453)),
    ((331.25, 54.1266, 170.0), (10.7655, -4.2759, -5.6495, 0.0, -1.3736, 10.7655)),
]


# ---- kinematics -------------------------------------------------------------
def test_zero_pose_matches_cad():
    T = kin.flange(np.zeros(6))
    assert np.allclose(T[:3, 3], [0.3494, -0.0087, 0.241])
    assert np.allclose(T[:3, 2], [0, 0, -1])  # tool face points down


@pytest.mark.parametrize("xyz,q_deg", CAD_IK)
def test_forward_matches_cad_study(xyz, q_deg):
    T = kin.forward(np.radians(q_deg))
    assert np.allclose(T[:3, 3] * 1000, xyz, atol=1e-3)
    assert np.allclose(T[:3, :3], kin.FLANGE0[:3, :3], atol=1e-4)  # angles above are rounded


@pytest.mark.parametrize("xyz,q_deg", CAD_IK)
def test_inverse_finds_cad_solution(xyz, q_deg):
    pose = kin.tool_down_pose(*(np.array(xyz) / 1000))
    q = kin.inverse(pose)
    assert np.allclose(np.degrees(q), q_deg, atol=1e-3)


def test_ik_round_trip_random_poses():
    rng = np.random.default_rng(0)
    n = 0
    for _ in range(400):
        q = rng.uniform(kin.LIMITS[:6, 0], kin.LIMITS[:6, 1])
        pose = kin.forward(q)
        sols = kin.inverse_all(pose)
        assert sols, "the pose a joint vector reaches must have an IK solution"
        assert any(np.allclose(s, q, atol=1e-6) for s in sols)
        for s in sols:
            assert np.allclose(kin.forward(s), pose, atol=1e-9)
        n += len(sols)
    assert n >= 400


def test_jacobian_matches_finite_difference():
    q = np.radians([10, -20, 15, 30, -25, 40])
    J = kin.jacobian(q)
    eps = 1e-7
    for i in range(6):
        dq = np.zeros(6)
        dq[i] = eps
        dp = (kin.forward(q + dq)[:3, 3] - kin.forward(q - dq)[:3, 3]) / (2 * eps)
        assert np.allclose(J[:3, i], dp, atol=1e-6)


def test_platter_frame_and_bed_axes():
    P = kin.platter([0, 0])
    assert np.allclose(P[:3, 3], [0.3, 0, 0.155])
    # B tilts about a line through the platter top surface: the centre stays put
    assert np.allclose(kin.platter([radians(25), 0])[:3, 3], [0.3, 0, 0.155], atol=1e-9)
    # C turns the platter about its own centre
    Pc = kin.platter([0, radians(90)])
    assert np.allclose(Pc[:3, 0], [0, 1, 0], atol=1e-9)
    # negative B tips the far edge up, towards the arm
    edge = kin.platter([radians(-20), 0]) @ np.array([0.1, 0, 0, 1])
    assert edge[2] > 0.155


def test_bed_reach_from_design_review():
    """The review: tool reached the centre, 12 mid-ring and 12 rim points 15 mm above the level platter."""
    for r in (0.0, 0.0625, 0.125):
        for a in np.linspace(0, 2 * np.pi, 12, endpoint=False):
            pose = kin.tool_down_pose(0.3 + r * np.cos(a), r * np.sin(a), 0.170)
            assert kin.inverse_all(pose), f"no solution at r={r}, angle={np.degrees(a):.0f}"


# ---- planning ---------------------------------------------------------------
def test_joint_move_respects_limits():
    q1 = kin.READY.copy()
    q1[[0, 6, 7]] = radians(40), radians(-20), radians(120)
    t = tr.joint_move(kin.READY, q1)
    t.check_limits()
    assert np.allclose(t.q[-1], q1)


def test_platter_move_tracks_the_turning_platter():
    """Tool must stay over the same spot on the part while the bed tilts and turns."""
    spot = program.on_platter(0.03, 0.02, 0.04)
    q0 = tr.platter_move(kin.READY, spot).q[-1]
    t = tr.platter_move(q0, spot, bed1=(radians(-20), radians(90)))
    t.check_limits()
    cell = kin.Workcell()
    for q in t.q[:: max(1, len(t.q) // 50)]:
        X = cell.tcp_in_platter(q)
        assert np.allclose(X[:3, 3], spot[:3, 3], atol=1e-6)
    assert abs(t.q[-1][6] - radians(-20)) < 1e-9 and abs(t.q[-1][7] - radians(90)) < 1e-9


def test_demo_program_is_valid():
    t = program.demo_program()
    t.check_limits()
    assert 30 < t.duration < 80
    assert [e for _, e in t.events] == ["open", "close", "open"]
    v = np.abs(np.diff(t.q, axis=0)) / tr.DT
    assert np.all(v.max(axis=0) <= kin.VMAX + 1e-9)


# ---- protocol ---------------------------------------------------------------
def test_frame_round_trip():
    pts = [np.linspace(-1, 1, 8), np.zeros(8)]
    payload = p.points_payload(pts)
    assert len(payload) == 1 + 2 * 32
    frames = p.Parser().feed(p.encode(p.Msg.POINTS, payload, 7))
    assert frames == [(p.Msg.POINTS, 7, payload)]


def test_status_layout():
    raw = bytes(96)
    s = p.Status.from_payload(raw)
    assert len(s.measured) == 8 and len(s.current) == 8 and len(s.winding_temp) == 8
    assert p.Status.STRUCT.size == 96


# ---- the real-time simulator ----------------------------------------------
@pytest.mark.skipif(not SIM.exists(), reason="build the simulator first (cmake --build build)")
def test_link_runs_a_move_on_the_simulator():
    from arm.link import ArmLink

    link = ArmLink.simulator(str(SIM))
    try:
        link.home()
        link.enable()
        q0 = np.array(link.status.measured)
        q1 = q0.copy()
        q1[[0, 6, 7]] += radians(10), radians(-5), radians(30)
        link.run(tr.joint_move(q0, q1))
        s = link.status
        assert s.state == p.State.READY and s.faults == p.Fault.NONE
        assert np.allclose(s.measured, q1, atol=radians(0.05))
    finally:
        link.close()
