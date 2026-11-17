"""Field evaluation of the 2D safety LiDAR (pure Python, tests/test_safety_fields.py).

Like a real safety laser scanner, the scanner only reports two signals per
field: *free* or *occupied* (OSSD style, TRUE = safe). The decision what to
do with them (slow down, protective stop, Reset + Start) is the PLC's
(FB_LidarSafety).

* Fields are axis-aligned rectangles in world coordinates (config.yaml ->
  lidar.fields), so they are easy to draw on the web panel later.
* Ray i of N covers the angle ``fov/2 - i * fov/(N-1)`` (index 0 = left-most
  ray), verified in stage 1 with the conveyor leg at -109 deg.
* A field counts as occupied when at least ``min_points`` rays hit it
  (one stray reading must not stop the line).
* Releasing a field is delayed by ``release_delay_s``: a walking person's
  legs open gaps in the scan, and the field must not flicker free/occupied.
* ``lidar_ok`` is FALSE when the scan is missing, has the wrong size or
  contains NaN; the PLC then latches a protective stop (scanner fault).
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Sequence

Rect = tuple[float, float, float, float]       # x_min, x_max, y_min, y_max (world)


@dataclass(frozen=True)
class ScannerPose:
    x: float
    y: float
    yaw: float                  # rotation of the scanner's forward axis about z [rad]


def ray_points(ranges: Sequence[float], fov: float,
               pose: ScannerPose) -> list[tuple[float, float]]:
    """World (x, y) of every finite reading."""
    n = len(ranges)
    step = fov / (n - 1) if n > 1 else 0.0
    points = []
    for i, r in enumerate(ranges):
        if not math.isfinite(r):
            continue
        angle = pose.yaw + fov / 2 - i * step
        points.append((pose.x + r * math.cos(angle), pose.y + r * math.sin(angle)))
    return points


def count_in(points: Sequence[tuple[float, float]], rect: Rect) -> int:
    x_min, x_max, y_min, y_max = rect
    return sum(1 for x, y in points if x_min <= x <= x_max and y_min <= y <= y_max)


def scan_valid(ranges: Sequence[float] | None, expected_rays: int) -> bool:
    return (ranges is not None and len(ranges) == expected_rays
            and not any(math.isnan(r) for r in ranges))


@dataclass
class DelayedRelease:
    """Occupied immediately, free only after *delay* seconds without a hit."""

    delay: float
    _last_hit: float = field(default=-math.inf)

    def update(self, occupied_now: bool, now: float) -> bool:
        """Return TRUE when the field is free."""
        if occupied_now:
            self._last_hit = now
        return now - self._last_hit >= self.delay


class FieldEvaluator:
    """Turns one scan into the three safety signals for the PLC."""

    def __init__(self, pose: ScannerPose, fov: float, rays: int, warning: Rect,
                 protective: Rect, min_points: int, release_delay_s: float) -> None:
        self.pose, self.fov, self.rays = pose, fov, rays
        self.fields = {"warn": warning, "prot": protective}
        self.min_points = min_points
        self.release = {name: DelayedRelease(release_delay_s) for name in self.fields}
        self.hits = {name: 0 for name in self.fields}
        self.points: list[tuple[float, float]] = []     # last scan, world (x, y)

    def panel_points(self, max_range: float, every: int = 2) -> list[list[float]]:
        """Thinned scan points near the scanner, rounded to cm (web panel plan view)."""
        px, py = self.pose.x, self.pose.y
        return [[round(x, 2), round(y, 2)] for x, y in self.points[::every]
                if (x - px) ** 2 + (y - py) ** 2 <= max_range ** 2]

    def evaluate(self, ranges: Sequence[float] | None, now: float) -> dict[str, bool]:
        if not scan_valid(ranges, self.rays):
            # A faulty scanner never reports a free field (fail-safe).
            self.hits = {name: 0 for name in self.fields}
            self.points = []
            for release in self.release.values():
                release.update(True, now)
            return {"warn_free": False, "prot_free": False, "lidar_ok": False}
        points = self.points = ray_points(ranges, self.fov, self.pose)
        free = {}
        for name, rect in self.fields.items():
            self.hits[name] = count_in(points, rect)
            free[name] = self.release[name].update(self.hits[name] >= self.min_points, now)
        return {"warn_free": free["warn"], "prot_free": free["prot"], "lidar_ok": True}
