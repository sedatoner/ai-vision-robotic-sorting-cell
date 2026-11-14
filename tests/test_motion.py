"""Unit tests for the motion helpers used by the operator figure."""

import math

from motion import gait_angles, heading, standing_angles, step_towards


def test_step_moves_at_speed():
    pos, arrived = step_towards((0.0, 0.0), (10.0, 0.0), speed=1.0, dt=0.5)
    assert pos == (0.5, 0.0) and not arrived


def test_step_never_overshoots():
    pos, arrived = step_towards((0.0, 0.0), (0.1, 0.0), speed=1.0, dt=0.5)
    assert pos == (0.1, 0.0) and arrived


def test_heading():
    assert math.isclose(heading((0, 0), (0, 1)), math.pi / 2)
    assert math.isclose(heading((1, 1), (0, 1)), math.pi)


def test_gait_and_standing_share_joint_names():
    assert set(gait_angles(1.0)) == set(standing_angles())
    assert all(v == 0.0 for v in standing_angles().values())
