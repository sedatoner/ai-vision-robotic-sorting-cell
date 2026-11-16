"""Locate a part under the robot's pick camera (classic 2D machine vision).

Pure OpenCV/numpy, no Webots import (tests/test_part_locator.py).

Why not YOLO here? The question at the pick station is only *where* the part
is, not *what* it is - the decision was already made at the inspection
camera. Parts (coloured plate, metal pins) are much brighter than the dark
rubber belt, so a brightness threshold + contour centroid is fast,
deterministic and easy to verify.

Steps:
1. Threshold the brightest colour channel (``value_threshold``).
2. Morphological opening removes belt-texture noise, closing fills scratches.
3. Each outer contour of plausible size (compared with the expected pixel
   area of one part at this camera height) is a candidate.
4. The centroid is projected onto the part's top-face plane; the candidate
   nearest to the nominal pick point inside ``search_radius_m`` wins.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence

import cv2
import numpy as np

from datagen.camera_model import PinholeCamera, pixel_to_plane


@dataclass(frozen=True)
class LocatorSettings:
    value_threshold: int        # 0..255, brighter than this = part
    area_ratio: tuple[float, float]   # accepted blob area / expected area
    search_radius_m: float      # max distance from the nominal pick point
    part_size_m: float          # edge length of the square part
    kernel_px: int = 5


@dataclass(frozen=True)
class PartLocation:
    x: float                    # world coordinates of the top-face centre [m]
    y: float
    pixel: tuple[float, float]
    area_ratio: float


def find_blobs(image_bgr: np.ndarray, settings: LocatorSettings) -> list[tuple[float, float, float]]:
    """(u, v, area_px) of every bright blob in the image."""
    value = image_bgr.max(axis=2)
    _, mask = cv2.threshold(value, settings.value_threshold, 255, cv2.THRESH_BINARY)
    kernel = np.ones((settings.kernel_px, settings.kernel_px), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, kernel)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    blobs = []
    for contour in contours:
        moments = cv2.moments(contour)
        if moments["m00"] > 0:
            blobs.append((moments["m10"] / moments["m00"], moments["m01"] / moments["m00"],
                          moments["m00"]))
    return blobs


def expected_area_px(camera: PinholeCamera, depth_m: float, part_size_m: float) -> float:
    """Pixel area of a part's top face seen from straight above at *depth_m*."""
    side_px = part_size_m * camera.focal_px / depth_m
    return side_px * side_px


def locate_part(image_bgr: np.ndarray, camera: PinholeCamera,
                cam_position: Sequence[float], cam_rotation: np.ndarray,
                part_top_z: float, nominal_xy: Sequence[float],
                settings: LocatorSettings) -> PartLocation | None:
    """Best part location in world coordinates, or None if no part is found."""
    depth = float(cam_position[2]) - part_top_z
    expected = expected_area_px(camera, depth, settings.part_size_m)
    low, high = settings.area_ratio
    best: PartLocation | None = None
    best_distance = settings.search_radius_m
    for u, v, area in find_blobs(image_bgr, settings):
        ratio = area / expected
        if not low <= ratio <= high:
            continue
        point = pixel_to_plane(camera, u, v, cam_position, cam_rotation, part_top_z)
        distance = float(np.hypot(point[0] - nominal_xy[0], point[1] - nominal_xy[1]))
        if distance <= best_distance:
            best_distance = distance
            best = PartLocation(float(point[0]), float(point[1]), (u, v), ratio)
    return best
