"""UR5e controller.

Stage 1: moves the arm to the configured home pose and checks the vacuum
Connector. With the controller argument ``--demo`` it then cycles
home <-> demo_pose in joint space to show that the arm is driven.
Stage 5 replaces this with the pick-and-place sequence commanded by the PLC.
"""

from __future__ import annotations

import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "lib"))

from controller import Robot  # noqa: E402  (Webots module)

from sim_config import load_config, setup_logging  # noqa: E402

log = setup_logging("ur5e")


class UR5e:
    """Joint-space I/O wrapper for the UR5e."""

    def __init__(self) -> None:
        self.robot = Robot()
        self.time_step = int(self.robot.getBasicTimeStep())
        self.cfg = load_config()["robot"]
        self.joint_names = list(self.cfg["home_pose"])
        self.motors = {n: self.robot.getDevice(n) for n in self.joint_names}
        self.sensors = {n: self.robot.getDevice(f"{n}_sensor") for n in self.joint_names}
        for name in self.joint_names:
            self.motors[name].setVelocity(self.cfg["joint_speed_rad_s"])
            self.sensors[name].enable(self.time_step)
        self.vacuum = self.robot.getDevice("vacuum")
        self.vacuum.enablePresence(self.time_step)

    def command(self, pose: dict[str, float]) -> None:
        for name, angle in pose.items():
            self.motors[name].setPosition(angle)

    def at(self, pose: dict[str, float]) -> bool:
        """True when every joint is within tolerance of *pose*."""
        tol = self.cfg["position_tolerance_rad"]
        return all(abs(self.sensors[n].getValue() - pose[n]) < tol for n in pose)

    def move_to(self, pose: dict[str, float], label: str) -> bool:
        """Command *pose* and step until it is reached. False if Webots quits."""
        self.command(pose)
        start = self.robot.getTime()
        while self.robot.step(self.time_step) != -1:
            if self.at(pose):
                log.info("Reached '%s' in %.2f s (vacuum presence=%d)", label,
                         self.robot.getTime() - start, self.vacuum.getPresence())
                return True
        return False

    def wait(self, seconds: float) -> bool:
        end = self.robot.getTime() + seconds
        while self.robot.getTime() < end:
            if self.robot.step(self.time_step) == -1:
                return False
        return True

    def run(self, demo: bool) -> None:
        if not self.move_to(self.cfg["home_pose"], "home"):
            return
        if not demo:
            while self.robot.step(self.time_step) != -1:
                pass
            return
        log.info("Demo mode: cycling home <-> demo_pose")
        poses = [(self.cfg["demo_pose"], "demo_pose"), (self.cfg["home_pose"], "home")]
        while True:
            for pose, label in poses:
                if not (self.move_to(pose, label) and self.wait(self.cfg["demo_dwell_s"])):
                    return


if __name__ == "__main__":
    UR5e().run(demo="--demo" in sys.argv)
