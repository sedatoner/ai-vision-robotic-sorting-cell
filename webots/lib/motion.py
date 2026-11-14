"""Small, pure motion helpers (testable without Webots)."""

from __future__ import annotations

import math


def step_towards(position: tuple[float, float], target: tuple[float, float],
                 speed: float, dt: float) -> tuple[tuple[float, float], bool]:
    """Move a 2D point towards *target* at *speed* for *dt* seconds.

    Returns ``(new_position, arrived)``. Never overshoots the target.
    """
    dx, dy = target[0] - position[0], target[1] - position[1]
    distance = math.hypot(dx, dy)
    max_step = speed * dt
    if distance <= max_step or distance == 0.0:
        return (target[0], target[1]), True
    scale = max_step / distance
    return (position[0] + dx * scale, position[1] + dy * scale), False


def heading(position: tuple[float, float], target: tuple[float, float]) -> float:
    """Yaw angle [rad] pointing from *position* to *target* (0 = +x)."""
    return math.atan2(target[1] - position[1], target[0] - position[0])


def gait_angles(phase: float, amplitude: float = 0.4) -> dict[str, float]:
    """Simple sinusoidal walking pose for the Pedestrian PROTO hidden fields."""
    swing = amplitude * math.sin(phase)
    knee = 0.5 * amplitude * (1.0 + math.cos(phase))
    knee_other = 0.5 * amplitude * (1.0 - math.cos(phase))
    return {
        "rightLegAngle": swing,
        "leftLegAngle": -swing,
        "rightLowerLegAngle": knee,
        "leftLowerLegAngle": knee_other,
        "rightArmAngle": -0.6 * swing,
        "leftArmAngle": 0.6 * swing,
    }


def standing_angles() -> dict[str, float]:
    """All animated joints at zero (standing still)."""
    return {name: 0.0 for name in gait_angles(0.0)}
