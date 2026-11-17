"""LiDAR field evaluation: geometry, min points, delayed release, scanner fault."""

import math

import pytest

from safety_fields import DelayedRelease, FieldEvaluator, ScannerPose, ray_points

FOV = math.radians(270)
RAYS = 541
POSE = ScannerPose(0.5, 0.45, math.pi / 2)          # looks towards +y (operator aisle)
WARN = (-1.0, 2.0, 0.5, 2.2)
PROT = (-0.6, 1.6, 0.5, 1.3)


def scan_with_person(x, y, radius=0.12):
    """Range image with a round 'leg' at world (x, y), nothing else in range."""
    ranges = [math.inf] * RAYS
    dx, dy = x - POSE.x, y - POSE.y
    dist = math.hypot(dx, dy)
    bearing = math.atan2(dy, dx) - POSE.yaw
    half = math.asin(min(1.0, radius / dist))
    for i in range(RAYS):
        angle = FOV / 2 - i * FOV / (RAYS - 1)
        if abs(angle - bearing) <= half:
            ranges[i] = dist - radius
    return ranges


def make():
    return FieldEvaluator(POSE, FOV, RAYS, WARN, PROT, min_points=2, release_delay_s=0.5)


def test_ray_index_convention_matches_stage1_measurement():
    # Stage 1: conveyor leg seen at 0.92 m, -109 deg -> right of the scanner, near the belt end
    ranges = [math.inf] * RAYS
    index = round((FOV / 2 - math.radians(-109)) / (FOV / (RAYS - 1)))
    ranges[index] = 0.92
    (x, y), = ray_points(ranges, FOV, POSE)
    assert (x, y) == pytest.approx((1.37, 0.15), abs=0.02)


@pytest.mark.parametrize("position, expected", [
    ((0.5, 3.0), (True, True)),       # outside
    ((0.5, 1.8), (False, True)),      # warning field only
    ((0.5, 1.0), (False, False)),     # protective field
])
def test_operator_positions(position, expected):
    result = make().evaluate(scan_with_person(*position), now=0.0)
    assert (result["warn_free"], result["prot_free"]) == expected
    assert result["lidar_ok"]


def test_single_stray_reading_is_ignored():
    ranges = [math.inf] * RAYS
    ranges[RAYS // 2] = 0.6                               # one ray straight ahead, in both fields
    assert make().evaluate(ranges, 0.0)["prot_free"]


def test_field_released_only_after_delay():
    evaluator = make()
    assert not evaluator.evaluate(scan_with_person(0.5, 1.0), 0.0)["prot_free"]
    empty = [math.inf] * RAYS
    assert not evaluator.evaluate(empty, 0.3)["prot_free"]
    assert evaluator.evaluate(empty, 0.6)["prot_free"]


@pytest.mark.parametrize("ranges", [None, [math.inf] * 10, [math.nan] * RAYS])
def test_bad_scan_is_a_fault_and_never_free(ranges):
    result = make().evaluate(ranges, 0.0)
    assert result == {"warn_free": False, "prot_free": False, "lidar_ok": False}


def test_delayed_release_helper():
    release = DelayedRelease(1.0)
    assert release.update(False, 0.0)                     # never occupied -> free
    assert not release.update(True, 1.0)
    assert not release.update(False, 1.5)
    assert release.update(False, 2.0)


def test_panel_points_thinned_and_limited_to_range():
    evaluator = make()
    evaluator.evaluate(scan_with_person(0.5, 1.0), 0.0)
    near = evaluator.panel_points(max_range=1.0, every=1)
    assert near and all(abs(x - 0.5) < 0.2 and 0.8 < y < 1.0 for x, y in near)
    assert evaluator.panel_points(max_range=0.3, every=1) == []
