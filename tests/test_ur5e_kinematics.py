"""UR5e forward / inverse kinematics (tool pointing down)."""

import math

import numpy as np
import pytest

import ur5e_kinematics as kin

TOOL = 0.08
HOME = (math.pi / 2, -math.pi / 2, math.pi / 2, -math.pi / 2, -math.pi / 2, 0.0)


def test_home_pose_matches_hand_calculation():
    # pan 90 deg: arm plane along +y, sideways offset Y_OFFSET towards -x.
    # reach = forearm + D5, height = D1 + upper arm - flange - tool
    tcp = kin.tcp_position(HOME, TOOL)
    expected = (-kin.Y_OFFSET, kin.A3 + kin.D5, kin.D1 + kin.A2 - kin.FLANGE - TOOL)
    assert tcp == pytest.approx(expected, abs=1e-4)


@pytest.mark.parametrize("target", [
    (0.0, 0.5, 0.02),        # pick position on the belt
    (0.05, 0.45, 0.25),      # home / camera pose
    (0.45, -0.10, -0.10),    # above the reject bin
    (-0.3, 0.4, 0.3),
])
def test_inverse_then_forward_round_trip(target):
    joints = kin.inverse(target, TOOL)
    assert kin.tcp_position(joints, TOOL) == pytest.approx(target, abs=1e-6)
    tool_axis = kin.tool_slot_pose(joints)[:3, 1]           # +y leaves the flange
    assert tool_axis == pytest.approx((0.0, 0.0, -1.0), abs=1e-6)
    assert joints[2] > 0                                      # elbow-up branch


def test_unreachable_targets_raise():
    with pytest.raises(kin.UnreachableError):
        kin.inverse((1.5, 0.0, 0.0), TOOL)
    with pytest.raises(kin.UnreachableError):
        kin.inverse((0.0, 0.05, 0.0), TOOL)                   # inside the base column


def test_camera_looks_down_and_view_position_centres_it():
    mount = (0.07, 0.02, 0.0)
    tcp = kin.view_position((0.0, 0.5), 0.2, TOOL, mount)
    cam = kin.camera_pose(kin.inverse(tcp, TOOL), mount)
    assert cam[:3, 0] == pytest.approx((0.0, 0.0, -1.0), abs=1e-6)   # view direction
    assert cam[:2, 3] == pytest.approx((0.0, 0.5), abs=1e-4)
    assert np.hypot(*(tcp[:2] - np.array([0.0, 0.5]))) == pytest.approx(
        math.hypot(0.07, 0.0), abs=0.02)                     # tool beside the camera


def test_transfer_moves_stay_above_parts_on_the_belt():
    """Joint moves to / from the reject bin must not sweep over the belt at part height.

    Regression: with place z = 0.65 the movej dipped to belt height downstream of the
    pick point and pushed the next (OK) part off the belt into the reject bin.
    """
    from sim_config import load_config

    cfg = load_config()
    robot, layout = cfg["robot"], cfg["layout"]
    base = np.array(robot["base_xyz"])
    part_top = layout["belt_top_z"] + layout["part_size_m"][2]
    clearance_z = part_top + 0.02 + 0.03            # pins (20 mm) + 30 mm margin
    held_part = layout["part_size_m"][2] + robot["grasp_gap"]
    view = kin.view_position(np.array([layout["pick_x"], 0.0]) - base[:2],
                             part_top + robot["view_height"] - base[2], TOOL,
                             robot["pick_camera"]["mount_xyz"]) + base
    place = np.array(robot["place_xyz"])
    moves = []
    for y in (-0.06, 0.0, 0.06):                     # possible part positions across the belt
        above = np.array([layout["pick_x"], y, part_top + robot["approach_height"]])
        moves.append((above, place, held_part))      # carrying the part
    moves.append((place, view, 0.0))                 # empty tool back home
    for start, goal, hanging in moves:
        q0 = np.array(kin.inverse(start - base, TOOL))
        q1 = np.array(kin.inverse(goal - base, TOOL))
        for s in np.linspace(0.0, 1.0, 101):
            p = kin.tcp_position(q0 + (q1 - q0) * s, TOOL) + base
            over_belt = abs(p[1]) < layout["belt_width"] / 2 + 0.05
            if over_belt:
                assert p[2] - hanging > clearance_z, f"dips to z={p[2]:.3f} at {p.round(3)}"
