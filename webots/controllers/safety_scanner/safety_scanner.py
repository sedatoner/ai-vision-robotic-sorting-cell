"""Safety scanner controller: reads the 2D LiDAR.

Stage 1: logs the nearest detected point so the sensor can be checked.
Stage 6 adds the protective/warning field evaluation and sends the result
to the PLC (the PLC alone decides to slow down or stop the cell).
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "lib"))

from controller import Robot  # noqa: E402  (Webots module)

from sim_config import load_config, setup_logging  # noqa: E402

log = setup_logging("safety_scanner")


def nearest_point(ranges: list[float], fov: float) -> tuple[float, float] | None:
    """Return (distance, angle) of the closest finite reading, angle 0 = straight ahead.

    Assumption: index 0 is the left-most ray (+fov/2); verified in stage 6.
    """
    n = len(ranges)
    best: tuple[float, float] | None = None
    for i, r in enumerate(ranges):
        if not math.isfinite(r):
            continue
        if best is None or r < best[0]:
            angle = fov / 2 - i * fov / (n - 1)
            best = (r, angle)
    return best


def main() -> None:
    robot = Robot()
    time_step = int(robot.getBasicTimeStep())
    cfg = load_config()["lidar"]

    lidar = robot.getDevice(cfg["device_name"])
    lidar.enable(time_step)
    fov = lidar.getFov()
    log.info("LiDAR: %d rays, FOV %.1f deg, range %.2f-%.2f m",
             lidar.getHorizontalResolution(), math.degrees(fov),
             lidar.getMinRange(), lidar.getMaxRange())

    next_log = 0.0
    while robot.step(time_step) != -1:
        if robot.getTime() < next_log:
            continue
        next_log = robot.getTime() + cfg["log_period_s"]
        hit = nearest_point(list(lidar.getRangeImage()), fov)
        if hit:
            log.info("Nearest object: %.2f m at %+.0f deg", hit[0], math.degrees(hit[1]))
        else:
            log.info("No object in range")


if __name__ == "__main__":
    main()
