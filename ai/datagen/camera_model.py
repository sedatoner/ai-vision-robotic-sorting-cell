"""Pinhole camera model used to compute exact 2D bounding boxes.

Why not Webots' Recognition boxes? We know every product's 3D pose and size
in the simulator, so projecting its corners through the camera model gives a
deterministic, tight and testable label - no dependence on how Webots
estimates recognition boxes.

Conventions (Webots, FLU):
* World and node orientations are 3x3 rotation matrices (local -> world),
  as returned by ``Node.getOrientation()`` (row-major list of 9 floats).
* Camera frame: x = viewing direction, y = left, z = up.
* Image: u = column (to the right), v = row (downwards), origin top-left.
  So u grows with -y and v grows with -z of the camera frame.
* ``fieldOfView`` is the horizontal FOV; pixels are square.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Sequence

import numpy as np

BBox = tuple[float, float, float, float]   # (u_min, v_min, u_max, v_max) in pixels


@dataclass(frozen=True)
class PinholeCamera:
    """Intrinsics of a Webots camera."""

    width: int
    height: int
    fov: float          # horizontal field of view [rad]

    @property
    def focal_px(self) -> float:
        return (self.width / 2.0) / math.tan(self.fov / 2.0)

    def project(self, points_cam: np.ndarray) -> np.ndarray:
        """Project Nx3 camera-frame points to Nx2 pixel coordinates (u, v)."""
        depth = points_cam[:, 0]
        if np.any(depth <= 1e-6):
            raise ValueError("point behind or on the camera plane")
        f = self.focal_px
        u = self.width / 2.0 - f * points_cam[:, 1] / depth
        v = self.height / 2.0 - f * points_cam[:, 2] / depth
        return np.stack([u, v], axis=1)


    def pixel_ray(self, u: float, v: float) -> np.ndarray:
        """Unit-depth viewing ray (camera frame) through pixel (u, v); inverse of project()."""
        f = self.focal_px
        return np.array([1.0, (self.width / 2.0 - u) / f, (self.height / 2.0 - v) / f])


def pixel_to_plane(camera: PinholeCamera, u: float, v: float,
                   cam_position: Sequence[float], cam_rotation: np.ndarray,
                   plane_z: float) -> np.ndarray:
    """World point where the ray through pixel (u, v) meets the plane z = plane_z.

    Used by the robot's pick camera to turn a part centroid into a target.
    """
    direction = cam_rotation @ camera.pixel_ray(u, v)
    if abs(direction[2]) < 1e-9:
        raise ValueError("viewing ray parallel to the plane")
    origin = np.asarray(cam_position, dtype=float)
    distance = (plane_z - origin[2]) / direction[2]
    if distance <= 0:
        raise ValueError("plane behind the camera")
    return origin + distance * direction


def rotation_matrix(orientation: Sequence[float]) -> np.ndarray:
    """Turn Webots' 9-element row-major orientation into a 3x3 matrix."""
    return np.asarray(orientation, dtype=float).reshape(3, 3)


def box_corners(size: Sequence[float]) -> np.ndarray:
    """8 corners of a box centred in x/y whose bottom face lies at z = 0."""
    sx, sy, sz = (float(s) for s in size)
    return np.array([[x, y, z]
                     for x in (-sx / 2, sx / 2)
                     for y in (-sy / 2, sy / 2)
                     for z in (0.0, sz)])


def local_to_world(points: np.ndarray, position: Sequence[float],
                   rotation: np.ndarray) -> np.ndarray:
    """p_world = R * p_local + t for Nx3 points."""
    return points @ rotation.T + np.asarray(position, dtype=float)


def world_to_camera(points_world: np.ndarray, cam_position: Sequence[float],
                    cam_rotation: np.ndarray) -> np.ndarray:
    """p_cam = R^T * (p_world - t) for Nx3 points."""
    return (points_world - np.asarray(cam_position, dtype=float)) @ cam_rotation


def project_box(camera: PinholeCamera,
                cam_position: Sequence[float], cam_rotation: np.ndarray,
                obj_position: Sequence[float], obj_rotation: np.ndarray,
                size: Sequence[float]) -> BBox:
    """Axis-aligned pixel box enclosing the projection of a 3D box."""
    world = local_to_world(box_corners(size), obj_position, obj_rotation)
    uv = camera.project(world_to_camera(world, cam_position, cam_rotation))
    u_min, v_min = uv.min(axis=0)
    u_max, v_max = uv.max(axis=0)
    return float(u_min), float(v_min), float(u_max), float(v_max)


def yaw_rotation(yaw: float) -> np.ndarray:
    """Rotation about the world z-axis (used to plan poses before spawning)."""
    c, s = math.cos(yaw), math.sin(yaw)
    return np.array([[c, -s, 0.0], [s, c, 0.0], [0.0, 0.0, 1.0]])
