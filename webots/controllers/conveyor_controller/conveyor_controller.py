"""Conveyor controller: drives the belt motor and reads the two photo eyes.

Stage 1: the belt runs continuously at the nominal speed so the scene can be
checked. In later stages the speed command (Run / speed %) comes from the PLC
through the bridge; this controller will only execute it and report the
photo-eye states (it makes no decisions of its own).
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "lib"))

from controller import Robot  # noqa: E402  (Webots module)

from sim_config import load_config, setup_logging  # noqa: E402

log = setup_logging("conveyor")

PHOTO_EYES = ("pe_camera", "pe_pick")


class Conveyor:
    """Thin I/O wrapper around the belt motor and photo eyes."""

    def __init__(self) -> None:
        self.robot = Robot()
        self.time_step = int(self.robot.getBasicTimeStep())
        cfg = load_config()["conveyor"]
        self.nominal_speed = cfg["nominal_speed_mps"]
        self.direction = cfg["direction"]
        self.threshold = cfg["photo_eye_threshold"]

        self.motor = self.robot.getDevice("belt_motor")
        self.motor.setPosition(float("inf"))      # velocity control mode
        self.motor.setVelocity(0.0)

        self.eyes = {name: self.robot.getDevice(name) for name in PHOTO_EYES}
        for eye in self.eyes.values():
            eye.enable(self.time_step)
        self.eye_state = {name: False for name in PHOTO_EYES}

    def set_speed_percent(self, percent: float) -> None:
        """Command the belt speed as a percentage of the nominal speed (0..100)."""
        percent = max(0.0, min(100.0, percent))
        velocity = self.direction * self.nominal_speed * percent / 100.0
        limit = self.motor.getMaxVelocity()
        self.motor.setVelocity(max(-limit, min(limit, velocity)))

    def read_photo_eyes(self) -> dict[str, bool]:
        """Return True for every photo eye whose beam is interrupted."""
        return {name: eye.getValue() < self.threshold for name, eye in self.eyes.items()}

    def run(self) -> None:
        log.info("Conveyor started, nominal speed %.2f m/s", self.nominal_speed)
        self.set_speed_percent(100.0)
        while self.robot.step(self.time_step) != -1:
            state = self.read_photo_eyes()
            for name, blocked in state.items():
                if blocked != self.eye_state[name]:
                    log.info("%s -> %s", name, "BLOCKED" if blocked else "clear")
            self.eye_state = state


if __name__ == "__main__":
    Conveyor().run()
