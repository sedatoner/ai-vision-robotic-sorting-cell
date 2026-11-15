"""Tests for the pinhole projection used to label the dataset."""

import math

import numpy as np
import pytest

from datagen.camera_model import (PinholeCamera, box_corners, project_box,
                                  rotation_matrix, yaw_rotation)

CAM = PinholeCamera(640, 480, 0.8)
# Same mounting as VisionStation.proto: rotation 0 1 0 +90 deg (view axis -> world -z)
CAM_ROT = rotation_matrix([0, 0, 1, 0, 1, 0, -1, 0, 0])
CAM_POS = (-0.6, 0.0, 1.25)
BOX = (0.08, 0.08, 0.015)


def test_rotation_points_view_axis_down():
    assert np.allclose(CAM_ROT @ [1, 0, 0], [0, 0, -1])


def test_box_corners_bottom_at_zero():
    corners = box_corners(BOX)
    assert corners.shape == (8, 3)
    assert corners[:, 2].min() == 0.0 and corners[:, 2].max() == pytest.approx(0.015)


def test_centered_product_projects_to_image_centre():
    u0, v0, u1, v1 = project_box(CAM, CAM_POS, CAM_ROT, (-0.6, 0.0, 0.75), np.eye(3), BOX)
    assert (u0 + u1) / 2 == pytest.approx(320, abs=1e-6)
    assert (v0 + v1) / 2 == pytest.approx(240, abs=1e-6)
    # width: plate top (depth 0.485 m) dominates -> f * 0.08 / 0.485
    assert u1 - u0 == pytest.approx(CAM.focal_px * 0.08 / 0.485, rel=1e-6)


def test_image_axes_follow_world_axes():
    # +x world (flow direction) is "up" in the image, +y world is "left"
    _, v0, _, _ = project_box(CAM, CAM_POS, CAM_ROT, (-0.5, 0.0, 0.75), np.eye(3), BOX)
    u0, _, _, _ = project_box(CAM, CAM_POS, CAM_ROT, (-0.6, 0.1, 0.75), np.eye(3), BOX)
    centre = project_box(CAM, CAM_POS, CAM_ROT, (-0.6, 0.0, 0.75), np.eye(3), BOX)
    assert v0 < centre[1]
    assert u0 < centre[0]


def test_rotated_square_box_is_larger():
    straight = project_box(CAM, CAM_POS, CAM_ROT, (-0.6, 0, 0.75), np.eye(3), BOX)
    rotated = project_box(CAM, CAM_POS, CAM_ROT, (-0.6, 0, 0.75), yaw_rotation(math.pi / 4), BOX)
    assert rotated[2] - rotated[0] == pytest.approx((straight[2] - straight[0]) * math.sqrt(2), rel=1e-3)


def test_point_behind_camera_raises():
    with pytest.raises(ValueError):
        CAM.project(np.array([[-1.0, 0.0, 0.0]]))
