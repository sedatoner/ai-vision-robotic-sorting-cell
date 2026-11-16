"""Pick-camera part localisation on synthetic images."""

import math

import cv2
import numpy as np
import pytest

from datagen.camera_model import (PinholeCamera, local_to_world, pixel_to_plane, project_box,
                                  world_to_camera, yaw_rotation)
from part_locator import LocatorSettings, locate_part

CAM = PinholeCamera(320, 240, 0.9)
CAM_POS = (0.5, 0.0, 1.025)
CAM_ROT = np.array([[0.0, 0.0, 1.0], [0.0, 1.0, 0.0], [-1.0, 0.0, 0.0]])  # x-axis -> -z (down)
TOP_Z = 0.765
SETTINGS = LocatorSettings(value_threshold=70, area_ratio=(0.5, 2.0),
                           search_radius_m=0.10, part_size_m=0.08)


def render(parts):
    """Dark belt with bright square plates (top face) at (x, y, yaw)."""
    image = np.full((240, 320, 3), 30, np.uint8)
    half = 0.04
    corners = np.array([[half, half, 0], [-half, half, 0], [-half, -half, 0], [half, -half, 0]])
    for x, y, yaw in parts:
        world = local_to_world(corners, (x, y, TOP_Z), yaw_rotation(yaw))
        uv = CAM.project(world_to_camera(world, CAM_POS, CAM_ROT))
        cv2.fillPoly(image, [np.round(uv).astype(np.int32)], (200, 90, 40))
        centre_uv = CAM.project(world_to_camera(np.array([[x, y, TOP_Z]]), CAM_POS, CAM_ROT))[0]
        cv2.line(image, tuple(int(c) for c in centre_uv - 15), tuple(int(c) for c in centre_uv),
                 (15, 15, 15), 2)                            # scratch must not split the blob
    return image


def test_pixel_to_plane_inverts_projection():
    point = np.array([0.53, -0.04, TOP_Z])
    u, v = CAM.project(world_to_camera(point[None, :], CAM_POS, CAM_ROT))[0]
    assert pixel_to_plane(CAM, u, v, CAM_POS, CAM_ROT, TOP_Z) == pytest.approx(point, abs=1e-9)


@pytest.mark.parametrize("x, y, yaw", [(0.5, 0.0, 0.0), (0.47, 0.035, 0.6), (0.53, -0.04, -1.2)])
def test_part_found_within_two_millimetres(x, y, yaw):
    found = locate_part(render([(x, y, yaw)]), CAM, CAM_POS, CAM_ROT, TOP_Z, (0.5, 0.0), SETTINGS)
    assert found is not None
    assert math.hypot(found.x - x, found.y - y) < 0.002


def test_nearest_part_to_pick_point_wins():
    image = render([(0.38, 0.0, 0.0), (0.51, 0.02, 0.3)])
    found = locate_part(image, CAM, CAM_POS, CAM_ROT, TOP_Z, (0.5, 0.0), SETTINGS)
    assert found is not None and found.x == pytest.approx(0.51, abs=0.002)


def test_empty_belt_and_small_noise_give_none():
    image = render([])
    cv2.circle(image, (50, 50), 4, (255, 255, 255), -1)       # reflection, far too small
    assert locate_part(image, CAM, CAM_POS, CAM_ROT, TOP_Z, (0.5, 0.0), SETTINGS) is None


def test_project_box_consistent_with_expected_area():
    # top face only (height 0) seen from straight above is a square
    u0, v0, u1, v1 = project_box(CAM, CAM_POS, CAM_ROT, (0.5, 0.0, TOP_Z), np.eye(3),
                                 (0.08, 0.08, 0.0))
    side = 0.08 * CAM.focal_px / (CAM_POS[2] - TOP_Z)
    assert (u1 - u0, v1 - v0) == pytest.approx((side, side), rel=1e-6)
