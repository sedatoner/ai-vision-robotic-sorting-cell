"""UR5e controller: vision-guided pick-and-place commanded by the PLC.

Thin Webots glue around three pure, unit-tested modules (webots/lib):

* ``pick_program``    - PLC handshake + step sequence (what to do)
* ``arm_motion``      - joint / linear trajectories, speed factor (how to move)
* ``part_locator``    - pick camera image -> part position (where)

Per simulation step: read the newest ``cmd.robot`` from the bridge
(PickCmd + SpeedFactor), run the program, advance the trajectory, drive the
motors and the vacuum Connector, and publish ``robot.state`` (Busy / Done /
Error) back to the bridge.

Fail-safe: without a fresh command (bridge or PLC gone) the speed factor is
0, so the arm freezes on its path and PickCmd counts as FALSE.

With ``bridge.stubs.robot: true`` (stage 4 stand-in) the arm only parks in
its home pose and the cell supervisor moves the parts instead.
"""

from __future__ import annotations

import sys
import time
from pathlib import Path
from typing import Sequence

import cv2
import numpy as np

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "webots" / "lib"))
sys.path.insert(0, str(REPO_ROOT / "ai"))
sys.path.insert(0, str(REPO_ROOT))

from controller import Robot  # noqa: E402  (Webots module)

import ur5e_kinematics as kin  # noqa: E402
from arm_motion import ArmMotion  # noqa: E402
from bridge.protocol import CMD_ROBOT, ROBOT_STATE  # noqa: E402
from datagen.camera_model import PinholeCamera  # noqa: E402
from part_locator import LocatorSettings, locate_part  # noqa: E402
from pick_program import PickProgram, ProgramSettings  # noqa: E402
from sim_config import load_config, setup_logging  # noqa: E402
from sim_link import SimLink  # noqa: E402

log = setup_logging("ur5e")


class WebotsArm:
    """ArmPort implementation: motors, vacuum Connector and pick camera."""

    def __init__(self, robot: Robot, cfg: dict, layout: dict) -> None:
        self.robot = robot
        self.time_step = int(robot.getBasicTimeStep())
        self.cfg = cfg
        self.base = np.array(cfg["base_xyz"], dtype=float)
        self.tool_length = cfg["tool_length"]
        self.part_top_z = layout["belt_top_z"] + layout["part_size_m"][2]
        self.nominal_xy = (layout["pick_x"], 0.0)

        self.motors = [robot.getDevice(name) for name in kin.JOINT_NAMES]
        sensors = [robot.getDevice(f"{name}_sensor") for name in kin.JOINT_NAMES]
        for motor, sensor in zip(self.motors, sensors):
            motor.setVelocity(motor.getMaxVelocity())   # the trajectory limits speed
            sensor.enable(self.time_step)
        self.vacuum = robot.getDevice("vacuum")
        self.vacuum.enablePresence(self.time_step)
        self.vacuum_on = False

        cam_cfg = cfg["pick_camera"]
        self.camera = robot.getDevice(cam_cfg["device"])
        self.camera.enable(self.time_step)
        self.pinhole = PinholeCamera(self.camera.getWidth(), self.camera.getHeight(),
                                     self.camera.getFov())
        self.mount = cam_cfg["mount_xyz"]
        self.locator = LocatorSettings(
            value_threshold=cam_cfg["value_threshold"],
            area_ratio=tuple(cam_cfg["area_ratio"]),
            search_radius_m=cam_cfg["search_radius_m"],
            part_size_m=layout["part_size_m"][0])
        self.debug_dir = REPO_ROOT / cam_cfg["debug_dir"]

        robot.step(self.time_step)                      # sensors valid after one step
        start = [sensor.getValue() for sensor in sensors]
        self.motion = ArmMotion(start, self.tool_length,
                                cfg["max_joint_speed_rad_s"], cfg["linear_speed_mps"])

    # -------------------------------------------------------- ArmPort
    def motion_finished(self) -> bool:
        return self.motion.finished

    def move_joint(self, xyz: Sequence[float]) -> None:
        self.motion.move_joint(kin.inverse(np.asarray(xyz) - self.base, self.tool_length))

    def move_linear(self, xyz: Sequence[float]) -> None:
        self.motion.move_linear(np.asarray(xyz) - self.base)

    def set_vacuum(self, on: bool) -> None:
        self.vacuum_on = on

    def holding(self) -> bool:
        return self.vacuum.isLocked() and self.vacuum.getPresence() == 1

    def locate_part(self) -> tuple[float, float] | None:
        height, width = self.camera.getHeight(), self.camera.getWidth()
        image = np.frombuffer(self.camera.getImage(), np.uint8).reshape(height, width, 4)[:, :, :3]
        pose = kin.camera_pose(self.motion.setpoint, self.mount)
        found = locate_part(image, self.pinhole, pose[:3, 3] + self.base, pose[:3, :3],
                            self.part_top_z, self.nominal_xy, self.locator)
        if found is None:
            self._save_debug_image(image)
            return None
        log.info("Pick camera: blob at pixel (%.0f, %.0f), area ratio %.2f",
                 *found.pixel, found.area_ratio)
        return found.x, found.y

    # ------------------------------------------------------- per step
    def update(self, speed_factor: float) -> None:
        joints = self.motion.update(self.time_step / 1000.0, speed_factor)
        for motor, angle in zip(self.motors, joints):
            motor.setPosition(angle)
        if self.vacuum_on and not self.vacuum.isLocked() and self.vacuum.getPresence() == 1:
            self.vacuum.lock()
        elif not self.vacuum_on and self.vacuum.isLocked():
            self.vacuum.unlock()

    def view_xyz(self, height_above_part: float) -> tuple[float, float, float]:
        """World position of the suction point with the camera above the pick point."""
        nominal_base = np.asarray(self.nominal_xy) - self.base[:2]
        tcp = kin.view_position(nominal_base, self.part_top_z + height_above_part - self.base[2],
                                self.tool_length, self.mount)
        return tuple(float(v) for v in tcp + self.base)

    def _save_debug_image(self, image: np.ndarray) -> None:
        self.debug_dir.mkdir(parents=True, exist_ok=True)
        path = self.debug_dir / f"no_part_{self.robot.getTime():.1f}s.png"
        cv2.imwrite(str(path), np.ascontiguousarray(image))
        log.warning("Pick camera found no part, image saved to %s", path)


def main() -> None:
    cfg = load_config()
    r_cfg = cfg["robot"]
    robot = Robot()
    arm = WebotsArm(robot, r_cfg, cfg["layout"])
    settings = ProgramSettings(
        view_xyz=arm.view_xyz(r_cfg["view_height"]),
        place_xyz=tuple(r_cfg["place_xyz"]),
        part_top_z=arm.part_top_z,
        approach_height=r_cfg["approach_height"],
        grasp_gap=r_cfg["grasp_gap"],
        settle_time_s=r_cfg["settle_time_s"],
        grip_timeout_s=r_cfg["grip_timeout_s"],
        release_time_s=r_cfg["release_time_s"])

    if cfg["bridge"]["stubs"]["robot"]:
        log.info("Robot stub active (bridge.stubs.robot): arm parks at home, supervisor picks")
        arm.move_joint(settings.view_xyz)
        while robot.step(arm.time_step) != -1:
            arm.update(1.0)
        return

    program = PickProgram(arm, settings)
    link = SimLink(cfg["link"], subscribe=(CMD_ROBOT,))
    state_period = cfg["link"]["state_period_s"]
    log.info("UR5e ready: home %s, place %s", np.round(settings.view_xyz, 3), settings.place_xyz)

    last_state: dict | None = None
    last_sent = 0.0
    while robot.step(arm.time_step) != -1:
        link.poll()
        cmd = link.fresh(CMD_ROBOT)
        pick = bool(cmd and cmd.get("pick"))
        speed = float(cmd.get("speed_factor", 0.0)) if cmd else 0.0   # no command -> freeze

        program.update(pick, robot.getTime())
        arm.update(speed)

        state = {"busy": program.busy, "done": program.done, "error": program.error,
                 "step": program.step.value, "error_text": program.error_text}
        wall = time.monotonic()
        if state != last_state or wall - last_sent >= state_period:
            link.publish(ROBOT_STATE, state)
            last_state, last_sent = state, wall


if __name__ == "__main__":
    main()
