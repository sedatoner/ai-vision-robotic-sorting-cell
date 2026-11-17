"""View model of the web panel (pure Python, tests/test_web.py).

Turns the newest ``plc.status`` message from the bridge into exactly what the
browser shows. The important rule (CLAUDE.md requirement 6): the panel never
shows old data as if it were current.

* No ``plc.status`` for ``status_timeout_s`` -> quality **Bad** (bridge gone),
  every value is blanked.
* Bridge reports Stale / Bad (PLC heartbeat frozen / not connected) -> the PLC
  values are blanked; the quality badge says why.
* Simulation data (LiDAR, robot, belt) is only forwarded by the bridge while it
  is fresh, so ``None`` there means "no current data".

The panel only displays; it never derives a control decision.
"""

from __future__ import annotations

from typing import Any

GOOD, STALE, BAD = "Good", "Stale", "Bad"

# Mirror of docs/alarm_list.md (code -> name, priority, remedy)
ALARMS: dict[int, tuple[str, int, str]] = {
    1: ("E-Stop", 1, "Release the E-Stop, Reset, Start"),
    2: ("LiDAR fault", 1, "Check the scanner / bridge, Reset"),
    3: ("OPC UA bridge communication lost", 2, "Restart the bridge, Reset"),
    4: ("Camera / vision communication lost", 2, "Restart the vision service, Reset"),
    5: ("Robot timeout / error", 2, "Check the robot, Reset"),
    6: ("Protective stop", 3, "Leave the field, Reset, Start"),
}
ZONES = {0: "clear", 1: "warning", 2: "danger", 3: "fault"}
CLASS_NAMES = ("ok", "scratch", "color", "missing_pin")


def link_quality(status: dict[str, Any] | None, age_s: float | None, timeout_s: float) -> str:
    if status is None or age_s is None or age_s > timeout_s:
        return BAD
    return str(status.get("quality", BAD))


def active_alarms(plc: dict[str, Any]) -> list[dict[str, Any]]:
    """Latched alarms, most severe first."""
    alarms = []
    for code, (name, priority, remedy) in ALARMS.items():
        if plc.get(f"Alarms[{code}].Latched"):
            alarms.append({"code": code, "name": name, "priority": priority, "remedy": remedy,
                           "acked": bool(plc.get(f"Alarms[{code}].Acked")),
                           "cause_present": bool(plc.get(f"Alarms[{code}].Condition"))})
    return sorted(alarms, key=lambda a: (a["priority"], a["code"]))


def plc_view(plc: dict[str, Any]) -> dict[str, Any]:
    zone = plc.get("Safety.Zone")
    return {
        "state": plc.get("Status.StateText"),
        "state_code": plc.get("Status.State"),
        "ready_to_start": plc.get("Status.ReadyToStart"),
        "conveyor_run": plc.get("Conveyor.Run"),
        "conveyor_speed": plc.get("Conveyor.SpeedPercent"),
        "robot_pick_cmd": plc.get("Robot.PickCmd"),
        "speed_factor": plc.get("Safety.SpeedFactor"),
        "zone": ZONES.get(zone) if zone is not None else None,
        "protective_stop": plc.get("Safety.ProtectiveStop"),
        "ok_count": plc.get("Vision.OkCount"),
        "nok_count": plc.get("Vision.NokCount"),
        "pick_count": plc.get("Robot.PickCount"),
        "missing_results": plc.get("Vision.MissingResults"),
        "alarms": active_alarms(plc),
        "unacked_alarms": plc.get("Status.UnackedAlarms"),
    }


def inspection_view(vision: dict[str, Any] | None) -> dict[str, Any] | None:
    if not vision:
        return None
    return {"part": vision.get("part"), "label": vision.get("label", "none"),
            "conf": vision.get("conf"), "frame_seq": vision.get("frame_seq"),
            "inference_ms": vision.get("inference_ms"), "boxes": len(vision.get("boxes", []))}


def build_view(status: dict[str, Any] | None, age_s: float | None, camera_age_s: float | None,
               timeout_s: float) -> dict[str, Any]:
    """Everything the browser needs for one refresh."""
    quality = link_quality(status, age_s, timeout_s)
    bridge_alive = status is not None and age_s is not None and age_s <= timeout_s
    status = status if bridge_alive else {}
    plc = status.get("plc", {}) if quality == GOOD else {}
    safety = status.get("safety")
    robot = status.get("robot")
    return {
        "quality": quality,
        "bridge_alive": bridge_alive,
        "camera_live": camera_age_s is not None and camera_age_s <= timeout_s,
        "estop_pressed": status.get("estop_pressed"),
        "stubs": status.get("stubs"),
        "plc": plc_view(plc) if plc else None,
        "inspection": inspection_view(status.get("vision")),
        "lidar": None if not safety else {
            "warn_free": safety.get("warn_free"), "prot_free": safety.get("prot_free"),
            "lidar_ok": safety.get("lidar_ok"), "points": safety.get("points", [])},
        "robot": None if not robot else {
            "step": robot.get("step"), "busy": robot.get("busy"),
            "error": robot.get("error"), "error_text": robot.get("error_text", "")},
        "stats": status.get("stats"),
    }
