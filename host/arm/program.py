"""Ready-made programs for the Rev B workcell.

demo_program() is the showcase used by the simulator and the 3D preview:

  1. from the ready pose, pick a part from the platter rim
  2. place it at the platter centre
  3. the bed tilts 20 deg and turns 90 deg while the tool stays over the part
  4. trace a 50 mm circle on the tilted, turning part (all 8 axes at once)
  5. back to ready with the bed level

pick_and_place() is the plain building block for your own jobs.
"""

from __future__ import annotations

from dataclasses import dataclass
from math import cos, pi, radians, sin

import numpy as np

from . import kinematics as kin
from . import trajectory as tr


@dataclass
class PickSettings:
    approach: float = 0.06  # m above the part before going straight down
    grip_time: float = 0.4  # s for the gripper to open or close
    down_speed: float = 0.04  # m/s, straight down and up


def on_platter(x, y, h, yaw=0.0):
    """Tool pose in the platter frame: (x, y) on the face, h above it, pointing at it."""
    T = np.eye(4)
    T[:3, :3] = kin.rot([0, 0, 1], yaw) @ kin.FLANGE0[:3, :3]
    T[:3, 3] = [x, y, h]
    return T


def pick_and_place(q0, pick_xy, place_xy, s: PickSettings = PickSettings(), part_height=0.0):
    """Pick at pick_xy and place at place_xy, both on the platter (m, platter frame).

    The bed holds still. The tool stays square to the platter, so this works
    with the bed tilted too.
    """
    q = np.asarray(q0, float)
    h = part_height
    traj = tr.platter_move(q, on_platter(*pick_xy, h + s.approach)).with_event("open").label("Go above the part")
    traj = traj.then(tr.hold(traj.q[-1], s.grip_time))
    down = tr.platter_move(traj.q[-1], on_platter(*pick_xy, h), speed=s.down_speed).label("Straight down")
    traj = traj.then(down).with_event("close")
    traj = traj.then(tr.hold(traj.q[-1], s.grip_time))
    traj = traj.then(tr.platter_move(traj.q[-1], on_platter(*pick_xy, h + s.approach), speed=s.down_speed).label("Lift"))
    traj = traj.then(tr.platter_move(traj.q[-1], on_platter(*place_xy, h + s.approach)).label("Carry to the place spot"))
    down = tr.platter_move(traj.q[-1], on_platter(*place_xy, h), speed=s.down_speed).label("Straight down")
    traj = traj.then(down).with_event("open")
    traj = traj.then(tr.hold(traj.q[-1], s.grip_time))
    traj = traj.then(tr.platter_move(traj.q[-1], on_platter(*place_xy, h + s.approach), speed=s.down_speed).label("Lift"))
    return traj


def demo_program(start=kin.READY, tool: kin.Tool = kin.DEFAULT_TOOL) -> tr.Trajectory:
    q0 = np.asarray(start, float)
    traj = tr.hold(q0, 0.5).label("Ready pose over the platter")
    traj = traj.then(pick_and_place(traj.q[-1], (0.085, 0.0), (0.0, 0.0), part_height=0.010))

    # Tilt and turn the bed while the tool stays 40 mm over the part.
    keep = on_platter(0.0, 0.0, 0.050)
    traj = traj.then(
        tr.platter_move(traj.q[-1], keep, bed1=(radians(-20), radians(90)), speed=0.05).label(
            "Bed tilts 20 deg towards the arm and turns 90 deg; tool keeps station over the part"
        )
    )

    # Trace a 50 mm circle on the tilted part, 5 mm above it, while C keeps turning.
    r = 0.050
    traj = traj.then(tr.platter_move(traj.q[-1], on_platter(r, 0.0, 0.005), speed=0.04).label("Approach the circle"))
    b, c0 = traj.q[-1][6], traj.q[-1][7]

    def circle(s):
        a = 2 * pi * s
        return on_platter(r * cos(a), r * sin(a), 0.005, yaw=0.0)

    def bed(s):
        return (b, c0 - radians(90) * s)

    traj = traj.then(
        tr.platter_path(traj.q[-1], circle, bed, seconds=8.0).label("Trace a 50 mm circle on the part, all 8 axes moving")
    )
    traj = traj.then(tr.platter_move(traj.q[-1], on_platter(r, 0.0, 0.050), speed=0.04).label("Lift off"))
    traj = traj.then(tr.joint_move(traj.q[-1], q0).label("Back to ready, bed level"))
    traj = traj.then(tr.hold(q0, 0.5))
    traj.check_limits()
    return traj
