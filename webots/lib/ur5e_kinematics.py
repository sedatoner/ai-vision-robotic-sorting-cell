"""UR5e kinematics for a suction tool that always points straight down.

Pure numpy, no Webots import, so it is unit tested (tests/test_ur5e_kinematics.py).

Geometry: joint offsets copied from Webots' UR5e.proto (R2025a). Every joint
is a HingeJoint whose end point sits at ``translation`` (= anchor) with an
initial ``rotation`` R0, so one link is ``T = Trans(t) * Rot(axis, q) * R0``.
Frames are in the robot *base* frame (the UR5e node); the base is not rotated
in the world, so world = base + ``base_xyz``.

Why a geometric IK instead of a general solver? With the tool fixed
vertical, the problem splits into three easy parts:

1. ``shoulder_pan`` turns the arm plane towards the target. The arm plane is
   shifted sideways by ``Y_OFFSET`` (shoulder/elbow/wrist offsets), so the pan
   angle gets a small correction ``atan2(Y_OFFSET, reach)``.
2. ``shoulder_lift`` + ``elbow`` form a planar 2-link arm (law of cosines).
3. ``wrist_1`` keeps the tool vertical (lift + elbow + wrist_1 = -90 deg),
   ``wrist_2`` = -90 deg, ``wrist_3`` = 0 (a round suction cup needs no yaw).
"""

from __future__ import annotations

import math
from typing import Sequence

import numpy as np

JOINT_NAMES: tuple[str, ...] = (
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
)

# ---- UR5e.proto geometry [m] -------------------------------------------
D1 = 0.163              # base -> shoulder (z)
SHOULDER_Y = 0.138      # shoulder -> upper arm (y)
ELBOW_Y = -0.131        # upper arm -> forearm (y)
A2 = 0.425              # upper arm length
A3 = 0.392              # forearm length
WRIST2_Y = 0.127        # wrist_1 -> wrist_2 (y)
D5 = 0.100              # wrist_2 -> wrist_3 (z)
FLANGE = 0.100          # wrist_3 -> toolSlot (y)
Y_OFFSET = SHOULDER_Y + ELBOW_Y + WRIST2_Y   # sideways offset of the arm plane

HALF_PI = math.pi / 2


class UnreachableError(ValueError):
    """The requested tool position is outside the workspace."""


def rot_y(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0.0, s], [0.0, 1.0, 0.0], [-s, 0.0, c]])


def rot_z(angle: float) -> np.ndarray:
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])


def transform(rotation: np.ndarray, translation: Sequence[float]) -> np.ndarray:
    """4x4 homogeneous transform."""
    t = np.eye(4)
    t[:3, :3] = rotation
    t[:3, 3] = translation
    return t


# (translation, joint rotation function, initial rotation R0) per joint
_CHAIN = (
    ((0.0, 0.0, D1), rot_z, np.eye(3)),
    ((0.0, SHOULDER_Y, 0.0), rot_y, rot_y(HALF_PI)),
    ((0.0, ELBOW_Y, A2), rot_y, np.eye(3)),
    ((0.0, 0.0, A3), rot_y, rot_y(HALF_PI)),
    ((0.0, WRIST2_Y, 0.0), rot_z, np.eye(3)),
    ((0.0, 0.0, D5), rot_y, np.eye(3)),
)


def tool_slot_pose(joints: Sequence[float]) -> np.ndarray:
    """4x4 pose of the toolSlot frame in the base frame (its +y leaves the flange)."""
    pose = np.eye(4)
    for q, (translation, joint_rot, r0) in zip(joints, _CHAIN):
        pose = pose @ transform(joint_rot(q) @ r0, translation)
    return pose @ transform(np.eye(3), (0.0, FLANGE, 0.0))


def tcp_position(joints: Sequence[float], tool_length: float) -> np.ndarray:
    """Suction point in the base frame (tool_length along the toolSlot +y axis)."""
    return (tool_slot_pose(joints) @ np.array([0.0, tool_length, 0.0, 1.0]))[:3]


def inverse(position: Sequence[float], tool_length: float) -> tuple[float, ...]:
    """Joint angles that put the suction point at *position* (base frame), tool down.

    Uses the "elbow up" solution (elbow > 0), the same branch as the home pose.
    Raises UnreachableError outside the workspace.
    """
    px, py, pz = (float(v) for v in position)
    r_sq = px * px + py * py
    if r_sq <= Y_OFFSET ** 2:
        raise UnreachableError(f"target {position} too close to the base axis")
    reach = math.sqrt(r_sq - Y_OFFSET ** 2)          # distance in the arm plane
    pan = math.atan2(py, px) - math.atan2(Y_OFFSET, reach)

    # Planar 2-link problem: wrist_1 point relative to the shoulder.
    # Angles are measured from the vertical (z) towards the reach direction.
    x = reach - D5
    z = pz - D1 + FLANGE + tool_length
    cos_elbow = (x * x + z * z - A2 * A2 - A3 * A3) / (2.0 * A2 * A3)
    if not -1.0 <= cos_elbow <= 1.0:
        raise UnreachableError(f"target {position} out of reach")
    elbow = math.acos(cos_elbow)
    upper = math.atan2(x, z) - math.atan2(A3 * math.sin(elbow), A2 + A3 * math.cos(elbow))

    lift = upper - HALF_PI
    wrist_1 = -HALF_PI - lift - elbow
    return (pan, lift, elbow, wrist_1, -HALF_PI, 0.0)


def camera_pose(joints: Sequence[float], mount_xyz: Sequence[float]) -> np.ndarray:
    """4x4 pose of a camera on the toolSlot, looking along the toolSlot +y axis.

    The camera's x-axis (view direction) is turned onto +y by a +90 deg z
    rotation; this must match the Camera node in the world file.
    """
    return tool_slot_pose(joints) @ transform(rot_z(HALF_PI), mount_xyz)


def view_position(target_xy: Sequence[float], tcp_z: float, tool_length: float,
                  mount_xyz: Sequence[float], iterations: int = 5) -> np.ndarray:
    """Suction-point position (base frame) that puts the camera above *target_xy*.

    The camera sits beside the tool, and its sideways offset depends on the
    pan angle, so a few fixed-point iterations are used (converges in 2-3).
    """
    tcp = np.array([target_xy[0], target_xy[1], tcp_z], dtype=float)
    for _ in range(iterations):
        cam = camera_pose(inverse(tcp, tool_length), mount_xyz)[:3, 3]
        tcp[:2] -= cam[:2] - np.asarray(target_xy, dtype=float)
    return tcp
