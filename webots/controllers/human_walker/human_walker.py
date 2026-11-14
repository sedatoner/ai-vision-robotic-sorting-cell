"""Operator figure: walks between named positions to test the LiDAR zones.

Keyboard (click into the 3D view first):
    1 = outside the cell, 2 = warning zone, 3 = danger zone
Controller argument ``--auto`` cycles outside -> warning -> danger -> outside
automatically (for unattended demos); ``--manual`` = keyboard only.
Note: the world must pass at least one controller argument, otherwise the
Pedestrian PROTO switches to rigid mode and never starts this controller.

The Pedestrian PROTO is a supervisor, so this controller moves its own
translation/rotation fields and animates the leg/arm hidden fields.
"""

from __future__ import annotations

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "lib"))

from controller import Supervisor  # noqa: E402  (Webots module)

from motion import gait_angles, heading, standing_angles, step_towards  # noqa: E402
from sim_config import load_config, setup_logging  # noqa: E402

log = setup_logging("human")

KEY_TO_POSITION = {ord("1"): "outside", ord("2"): "warning", ord("3"): "danger"}
AUTO_SEQUENCE = ("outside", "warning", "danger", "warning", "outside")
STEP_FREQUENCY = 2.0 * math.pi * 0.9      # gait phase speed [rad/s]


class HumanWalker:
    def __init__(self) -> None:
        self.robot = Supervisor()
        self.time_step = int(self.robot.getBasicTimeStep())
        self.dt = self.time_step / 1000.0
        self.cfg = load_config()["human"]
        self.positions = {k: tuple(v) for k, v in self.cfg["positions"].items()}

        self_node = self.robot.getSelf()
        self.translation = self_node.getField("translation")
        self.rotation = self_node.getField("rotation")
        self.joint_fields = {name: self_node.getField(name) for name in standing_angles()}

        x, y, _ = self.translation.getSFVec3f()
        self.position = (x, y)
        self.target_name = "outside"
        self.phase = 0.0

        self.keyboard = self.robot.getKeyboard()
        self.keyboard.enable(self.time_step)
        self.auto = "--auto" in sys.argv
        self.auto_index = 0
        self.dwell_until = 0.0

    def _set_target(self, name: str) -> None:
        if name != self.target_name:
            self.target_name = name
            log.info("Walking to '%s' %s", name, self.positions[name])

    def _handle_input(self, arrived: bool) -> None:
        key = self.keyboard.getKey()
        while key != -1:
            if key in KEY_TO_POSITION:
                self.auto = False
                self._set_target(KEY_TO_POSITION[key])
            key = self.keyboard.getKey()
        if self.auto and arrived and self.robot.getTime() >= self.dwell_until:
            self.auto_index = (self.auto_index + 1) % len(AUTO_SEQUENCE)
            self._set_target(AUTO_SEQUENCE[self.auto_index])
            self.dwell_until = self.robot.getTime() + self.cfg["auto_dwell_s"]

    def _apply_pose(self, moving: bool, yaw: float | None) -> None:
        self.translation.setSFVec3f([self.position[0], self.position[1], self.cfg["hip_height"]])
        if yaw is not None:
            self.rotation.setSFRotation([0, 0, 1, yaw])
        angles = gait_angles(self.phase) if moving else standing_angles()
        for name, value in angles.items():
            self.joint_fields[name].setSFFloat(value)

    def run(self) -> None:
        log.info("Operator ready. Keys: 1=outside 2=warning 3=danger (auto=%s)", self.auto)
        arrived = True
        while self.robot.step(self.time_step) != -1:
            self._handle_input(arrived)
            target = self.positions[self.target_name]
            yaw = None if arrived and self.position == target else heading(self.position, target)
            self.position, arrived = step_towards(self.position, target, self.cfg["speed_mps"], self.dt)
            moving = not arrived
            if moving:
                self.phase += STEP_FREQUENCY * self.dt
            self._apply_pose(moving, yaw)


if __name__ == "__main__":
    HumanWalker().run()
