"""Vision station controller: enables the overhead camera.

Stage 1: only checks that the camera and its Recognition node work and logs
what the camera sees. Stage 2 adds dataset generation, stage 4 forwards the
images to the YOLO inference service.
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "lib"))

from controller import Robot  # noqa: E402  (Webots module)

from sim_config import load_config, setup_logging  # noqa: E402

log = setup_logging("vision")


def main() -> None:
    robot = Robot()
    time_step = int(robot.getBasicTimeStep())
    log_period = load_config()["vision"]["log_period_s"]

    camera = robot.getDevice("camera")
    camera.enable(time_step * 4)               # ~15 fps is enough for inspection
    camera.recognitionEnable(time_step * 4)
    log.info("Camera %dx%d, FOV %.2f rad", camera.getWidth(), camera.getHeight(),
             camera.getFov())

    next_log = 0.0
    while robot.step(time_step) != -1:
        if robot.getTime() < next_log:
            continue
        next_log = robot.getTime() + log_period
        objects = camera.getRecognitionObjects()
        if objects:
            summary = ", ".join(
                f"id {o.getId()} @px{tuple(o.getPositionOnImage())} size{tuple(o.getSizeOnImage())}"
                for o in objects
            )
            log.info("%d object(s) in view: %s", len(objects), summary)


if __name__ == "__main__":
    main()
