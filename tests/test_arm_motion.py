"""Trajectory generation and speed-factor scaling."""

import math

import numpy as np
import pytest

import ur5e_kinematics as kin
from arm_motion import ArmMotion, blend

TOOL = 0.08
DT = 0.016


def run_until_finished(motion, speed=1.0, limit=2000):
    steps = 0
    while not motion.finished and steps < limit:
        motion.update(DT, speed)
        steps += 1
    return steps * DT


def make_motion(start_xyz=(0.0, 0.5, 0.2)):
    return ArmMotion(kin.inverse(start_xyz, TOOL), TOOL, joint_speed=2.0, linear_speed=0.25)


def test_blend_profile():
    assert (blend(0.0), blend(0.5), blend(1.0)) == pytest.approx((0.0, 0.5, 1.0))
    assert blend(-1) == 0.0 and blend(2) == 1.0


def test_joint_move_reaches_target_in_planned_time():
    motion = make_motion()
    target = kin.inverse((0.45, -0.1, -0.1), TOOL)
    largest = max(abs(a - b) for a, b in zip(target, motion.setpoint))
    motion.move_joint(target)
    elapsed = run_until_finished(motion)
    assert motion.setpoint == pytest.approx(target)
    assert elapsed == pytest.approx(largest * math.pi / 2 / 2.0, abs=2 * DT)


def test_speed_factor_slows_down_and_zero_freezes():
    full, slow = make_motion(), make_motion()
    for motion in (full, slow):
        motion.move_linear((0.0, 0.5, 0.02))
    t_full = run_until_finished(full, 1.0)
    t_slow = run_until_finished(slow, 0.3)
    assert t_slow == pytest.approx(t_full / 0.3, rel=0.05)

    frozen = make_motion()
    frozen.move_linear((0.0, 0.5, 0.02))
    frozen.update(DT, 1.0)
    held = frozen.setpoint
    for _ in range(50):
        frozen.update(DT, 0.0)
    assert frozen.setpoint == held and not frozen.finished


def test_linear_move_stays_on_straight_line():
    motion = make_motion((0.0, 0.5, 0.2))
    motion.move_linear((0.05, 0.45, 0.02))
    start, goal = np.array((0.0, 0.5, 0.2)), np.array((0.05, 0.45, 0.02))
    direction = (goal - start) / np.linalg.norm(goal - start)
    while not motion.finished:
        motion.update(DT, 1.0)
        offset = motion.tcp() - start
        off_line = offset - direction * float(offset @ direction)
        assert np.linalg.norm(off_line) < 1e-6
    assert motion.tcp() == pytest.approx(goal, abs=1e-6)


def test_unreachable_linear_target_rejected_before_moving():
    motion = make_motion()
    with pytest.raises(kin.UnreachableError):
        motion.move_linear((2.0, 0.0, 0.0))
    assert motion.finished
