"""Conveyor controller: executes the PLC's belt command and reports the photo eyes.

The controller makes no decisions of its own:

* ``cmd.conveyor`` from the bridge (PLC outputs Run / SpeedPercent) sets the
  belt velocity.
* If no command has arrived for ``link.command_timeout_s`` (bridge or PLC
  gone), the belt stops, like a drive whose fieldbus goes quiet.
* The photo eyes are published as ``conveyor.state`` whenever they change,
  and at least every ``link.state_period_s``.

Start with controllerArgs ``--standalone`` to run the belt at 100 % without
a PLC (stage 1 scene check).
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "lib"))
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))   # repo root (bridge.protocol)

from controller import Robot  # noqa: E402  (Webots module)

from bridge.protocol import CMD_CONVEYOR, CONVEYOR_STATE  # noqa: E402
from sim_config import load_config, setup_logging  # noqa: E402
from sim_link import SimLink  # noqa: E402

log = setup_logging("conveyor")

PHOTO_EYES = {"pe_camera": "pe_camera", "pe_pick": "pe_pick"}   # device -> message key


class Conveyor:
    """Thin I/O wrapper around the belt motor and photo eyes."""

    def __init__(self, standalone: bool) -> None:
        self.robot = Robot()
        self.time_step = int(self.robot.getBasicTimeStep())
        cfg = load_config()
        c_cfg = cfg["conveyor"]
        self.nominal_speed = c_cfg["nominal_speed_mps"]
        self.direction = c_cfg["direction"]
        self.threshold = c_cfg["photo_eye_threshold"]
        self.state_period = cfg["link"]["state_period_s"]
        self.standalone = standalone

        self.motor = self.robot.getDevice("belt_motor")
        self.motor.setPosition(float("inf"))      # velocity control mode
        self.motor.setVelocity(0.0)
        self.eyes = {name: self.robot.getDevice(name) for name in PHOTO_EYES}
        for eye in self.eyes.values():
            eye.enable(self.time_step)

        self.link = None if standalone else SimLink(cfg["link"], subscribe=(CMD_CONVEYOR,))
        self.speed_percent = 0.0
        self.had_command = False

    def set_speed_percent(self, percent: float) -> None:
        """Command the belt speed as a percentage of the nominal speed (0..100)."""
        percent = max(0.0, min(100.0, percent))
        if percent == self.speed_percent:
            return
        self.speed_percent = percent
        velocity = self.direction * self.nominal_speed * percent / 100.0
        limit = self.motor.getMaxVelocity()
        self.motor.setVelocity(max(-limit, min(limit, velocity)))
        log.info("Belt speed %.0f %%", percent)

    def read_photo_eyes(self) -> dict[str, bool]:
        """True for every photo eye whose beam is interrupted."""
        return {key: self.eyes[name].getValue() < self.threshold
                for name, key in PHOTO_EYES.items()}

    def apply_command(self) -> None:
        self.link.poll()
        cmd = self.link.fresh(CMD_CONVEYOR)
        if cmd is None:
            if self.had_command:
                log.warning("No belt command from the bridge -> belt stopped")
                self.had_command = False
            self.set_speed_percent(0.0)
            return
        if not self.had_command:
            log.info("Belt commands received from the bridge")
            self.had_command = True
        self.set_speed_percent(cmd["speed_percent"] if cmd["run"] else 0.0)

    def run(self) -> None:
        mode = "standalone (100 %, no PLC)" if self.standalone else "PLC via bridge"
        log.info("Conveyor started, nominal speed %.2f m/s, mode: %s", self.nominal_speed, mode)
        if self.standalone:
            self.set_speed_percent(100.0)
        last_state: dict[str, bool] = {}
        last_sent = 0.0
        while self.robot.step(self.time_step) != -1:
            if self.link is None:
                continue
            self.apply_command()
            state = self.read_photo_eyes()
            now = time.monotonic()
            for key, value in state.items():
                if last_state and value != last_state.get(key):
                    log.info("Photo eye %s %s (t=%.2f s)", key, "ON" if value else "off",
                             self.robot.getTime())
            if state != last_state or now - last_sent >= self.state_period:
                self.link.publish(CONVEYOR_STATE, state)
                last_state, last_sent = state, now


if __name__ == "__main__":
    Conveyor(standalone="--standalone" in sys.argv).run()
