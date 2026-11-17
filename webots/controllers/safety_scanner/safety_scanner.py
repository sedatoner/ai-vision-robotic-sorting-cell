"""Safety scanner controller: 2D LiDAR field evaluation.

Every simulation step the range image is evaluated against the warning and
protective fields (webots/lib/safety_fields.py) and the result is sent to
the bridge as ``safety.state``:

    {"warn_free": bool, "prot_free": bool, "lidar_ok": bool, ...}

The scanner only reports; the PLC (FB_LidarSafety) decides to slow down to
30 %, to stop, and requires Reset + Start after a protective stop.
If this controller stops, the bridge sees no fresh message and reports the
fields as occupied (fail-safe).
"""

from __future__ import annotations

import math
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "webots" / "lib"))
sys.path.insert(0, str(REPO_ROOT))

from controller import Robot  # noqa: E402  (Webots module)

from bridge.protocol import SAFETY_STATE  # noqa: E402
from safety_fields import FieldEvaluator, ScannerPose  # noqa: E402
from sim_config import load_config, setup_logging  # noqa: E402
from sim_link import SimLink  # noqa: E402

log = setup_logging("safety_scanner")


def main() -> None:
    robot = Robot()
    time_step = int(robot.getBasicTimeStep())
    cfg = load_config()
    l_cfg = cfg["lidar"]

    lidar = robot.getDevice(l_cfg["device_name"])
    lidar.enable(time_step)
    rays = lidar.getHorizontalResolution()
    log.info("LiDAR: %d rays, FOV %.1f deg, range %.2f-%.2f m", rays,
             math.degrees(lidar.getFov()), lidar.getMinRange(), lidar.getMaxRange())

    evaluator = FieldEvaluator(
        ScannerPose(*l_cfg["pose_xy"], math.radians(l_cfg["yaw_deg"])),
        lidar.getFov(), rays,
        warning=tuple(l_cfg["warning_field"]), protective=tuple(l_cfg["protective_field"]),
        min_points=l_cfg["min_points"], release_delay_s=l_cfg["release_delay_s"])
    link = SimLink(cfg["link"])
    state_period = cfg["link"]["state_period_s"]

    last_state: dict | None = None
    last_sent = 0.0
    while robot.step(time_step) != -1:
        try:
            ranges = list(lidar.getRangeImage())
        except Exception:                       # noqa: BLE001 - any read error = scanner fault
            ranges = None
        state = evaluator.evaluate(ranges, robot.getTime())
        if state != last_state:
            log.info("Fields: warning %s, protective %s, scanner %s (rays in field: %s)",
                     "free" if state["warn_free"] else "OCCUPIED",
                     "free" if state["prot_free"] else "OCCUPIED",
                     "ok" if state["lidar_ok"] else "FAULT", evaluator.hits)
        wall = time.monotonic()
        if state != last_state or wall - last_sent >= state_period:
            link.publish(SAFETY_STATE, {**state, "hits": evaluator.hits,
                                        "points": evaluator.panel_points(l_cfg["panel_range_m"])})
            last_state, last_sent = state, wall


if __name__ == "__main__":
    main()
