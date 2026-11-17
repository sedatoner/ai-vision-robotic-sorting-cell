"""Signal mapping between the simulation messages and the PLC tags (pure Python).

Inputs  (simulation -> PLC):  ``plc_inputs()`` builds the desired tag values,
                              ``changed()`` keeps only what must be written.
Outputs (PLC -> simulation):  ``sim_commands()`` turns the subscribed PLC
                              outputs into belt / robot commands. If the data
                              quality is not Good, everything is commanded to
                              stop (fail-safe).
"""

from __future__ import annotations

from typing import Any

# PLC outputs the bridge subscribes to
OUTPUT_TAGS: tuple[str, ...] = (
    "Cell.Conveyor.Run", "Cell.Conveyor.SpeedPercent",
    "Cell.Robot.PickCmd", "Cell.Robot.SpeedFactor",
    "Cell.Status.State", "Cell.Status.StateText", "Cell.Status.ReadyToStart",
    "Cell.Status.PlcHeartbeat", "Cell.Status.ActiveAlarms", "Cell.Status.HighestPriority",
    "Cell.Safety.Zone", "Cell.Safety.ProtectiveStop",
    "Cell.Vision.LastDecision", "Cell.Vision.OkCount", "Cell.Vision.NokCount",
    "Cell.Robot.PickCount", "Cell.Status.UnackedAlarms",
    "Cell.Vision.MissingResults", "Cell.Safety.SpeedFactor",
)
ALARM_COUNT = 6                 # Cell.Alarms[1..6], docs/alarm_list.md
ALARM_TAGS: tuple[str, ...] = tuple(
    f"Cell.Alarms[{i}].{field}" for i in range(1, ALARM_COUNT + 1)
    for field in ("Latched", "Acked", "Condition"))

# Web panel buttons -> PLC pulse tags (the PLC clears each pulse itself)
HMI_BUTTONS: dict[str, str] = {
    "start": "Cell.Hmi.Start",
    "stop": "Cell.Hmi.Stop",
    "reset": "Cell.Hmi.Reset",
}


def plc_inputs(conveyor: dict[str, Any] | None, robot: dict[str, Any] | None,
               safety: dict[str, Any] | None, stubs: dict[str, bool],
               estop_ok: bool) -> dict[str, Any]:
    """Desired values of the PLC input tags.

    Missing messages (``None``) give the safe default FALSE. With the LiDAR stub
    the fields are reported free; that is only acceptable while the real scanner
    is not connected (stage 4).
    """
    conveyor = conveyor or {}
    robot = robot or {}
    if stubs.get("lidar"):
        safety = {"warn_free": True, "prot_free": True, "lidar_ok": True}
    safety = safety or {}
    return {
        "Cell.Conveyor.PhotoEyeCamera": bool(conveyor.get("pe_camera", False)),
        "Cell.Conveyor.PhotoEyePick": bool(conveyor.get("pe_pick", False)),
        "Cell.Robot.Busy": bool(robot.get("busy", False)),
        "Cell.Robot.Done": bool(robot.get("done", False)),
        "Cell.Robot.Error": bool(robot.get("error", False)),
        "Cell.Safety.WarnFieldFree": bool(safety.get("warn_free", False)),
        "Cell.Safety.ProtFieldFree": bool(safety.get("prot_free", False)),
        "Cell.Safety.LidarOk": bool(safety.get("lidar_ok", False)),
        "Cell.Safety.EStopOk": bool(estop_ok),
    }


def changed(desired: dict[str, Any], written: dict[str, Any]) -> dict[str, Any]:
    """Entries of *desired* that differ from what was last written."""
    return {tag: value for tag, value in desired.items() if written.get(tag) != value}


def sim_commands(plc_out: dict[str, Any], quality: str) -> tuple[dict[str, Any], dict[str, Any]]:
    """(conveyor command, robot command) for the Webots controllers."""
    if quality != "Good":
        return ({"run": False, "speed_percent": 0.0}, {"pick": False, "speed_factor": 0.0})
    conveyor = {"run": bool(plc_out.get("Cell.Conveyor.Run", False)),
                "speed_percent": float(plc_out.get("Cell.Conveyor.SpeedPercent", 0.0))}
    robot = {"pick": bool(plc_out.get("Cell.Robot.PickCmd", False)),
             "speed_factor": float(plc_out.get("Cell.Robot.SpeedFactor", 0.0))}
    return conveyor, robot


def rising(previous: bool, current: bool) -> bool:
    return current and not previous


def hmi_write(command: dict[str, Any]) -> dict[str, bool] | None:
    """PLC write for a panel button message, or None if it is not a known button."""
    tag = HMI_BUTTONS.get(str(command.get("button", "")).lower())
    return {tag: True} if tag else None
