"""Trajectory generator for the UR5e (pure Python, tests/test_arm_motion.py).

Two motion types, like a real robot controller:

* ``move_joint`` (UR: movej) - all joints interpolate together and arrive at
  the same time. Used for the large moves (to the bin, back home).
* ``move_linear`` (UR: movel) - the suction point travels on a straight line;
  every step is converted with the IK. Used to descend onto / lift off a part.

Both use a cosine velocity profile, s(t) = (1 - cos(pi * t/T)) / 2, so speed
starts and ends at zero. ``update(dt, speed_factor)`` advances the path
parameter by ``dt * speed_factor / T``: the PLC's speed factor (LiDAR warning
zone -> 30 %) slows the robot down on the same path, and 0 freezes it in
place (protective stop / lost link) without losing the motion.
"""

from __future__ import annotations

import math
from typing import Callable, Sequence

import numpy as np

import ur5e_kinematics as kin

Joints = tuple[float, ...]
PEAK_FACTOR = math.pi / 2       # peak / mean speed of the cosine profile


def blend(s: float) -> float:
    """Cosine time scaling 0..1 -> 0..1 with zero slope at both ends."""
    s = min(max(s, 0.0), 1.0)
    return (1.0 - math.cos(math.pi * s)) / 2.0


class ArmMotion:
    """Holds the current joint set-point and the active trajectory segment."""

    def __init__(self, start: Sequence[float], tool_length: float,
                 joint_speed: float, linear_speed: float) -> None:
        self.setpoint: Joints = tuple(float(q) for q in start)
        self.tool_length = tool_length
        self.joint_speed = joint_speed          # peak joint speed [rad/s]
        self.linear_speed = linear_speed        # peak tool speed [m/s]
        self._path: Callable[[float], Joints] | None = None
        self._duration = 0.0
        self._s = 0.0

    @property
    def finished(self) -> bool:
        return self._path is None

    def tcp(self) -> np.ndarray:
        """Current suction-point set-point in the base frame."""
        return kin.tcp_position(self.setpoint, self.tool_length)

    def move_joint(self, target: Sequence[float]) -> None:
        start = np.array(self.setpoint)
        goal = np.array(target, dtype=float)
        largest = float(np.max(np.abs(goal - start)))
        self._start(largest * PEAK_FACTOR / self.joint_speed,
                    lambda b: tuple(start + (goal - start) * b))

    def move_linear(self, target_xyz: Sequence[float]) -> None:
        """Straight line to *target_xyz* (base frame). Raises UnreachableError early."""
        start = self.tcp()
        goal = np.array(target_xyz, dtype=float)
        kin.inverse(goal, self.tool_length)                 # validate the end point
        distance = float(np.linalg.norm(goal - start))
        self._start(distance * PEAK_FACTOR / self.linear_speed,
                    lambda b: kin.inverse(start + (goal - start) * b, self.tool_length))

    def stop(self) -> None:
        """Abandon the current segment, keep the present set-point."""
        self._path = None

    def update(self, dt: float, speed_factor: float) -> Joints:
        """Advance the trajectory and return the new joint set-point."""
        if self._path is not None and speed_factor > 0.0:
            self._s = min(1.0, self._s + dt * speed_factor / self._duration)
            self.setpoint = self._path(blend(self._s))
            if self._s >= 1.0:
                self._path = None
        return self.setpoint

    def _start(self, duration: float, path: Callable[[float], Joints]) -> None:
        if duration < 1e-6:
            self._path = None
            return
        self._path, self._duration, self._s = path, duration, 0.0
