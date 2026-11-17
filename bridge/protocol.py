"""Message protocol between Webots controllers, the bridge and the vision service.

Transport: ZeroMQ PUB/SUB over localhost TCP (addresses in config.yaml -> link).
Every message is a multipart frame ``[topic, json]``; camera frames add a
third part with the JPEG bytes. Topics are plain strings so a subscriber can
filter by prefix.

Sockets::

    controllers, vision, web --PUB--> sim_to_bridge  (bridge SUB, bound)
    bridge                   --PUB--> bridge_to_sim  (controllers, vision, web SUB)
    vision_camera            --PUB--> camera_frames  (vision service, web panel)

Only states and commands travel here; every control decision stays in the PLC.
"""

from __future__ import annotations

import json
from typing import Any

# ---- Webots / vision -> bridge -----------------------------------------
CONVEYOR_STATE = "conveyor.state"      # {"pe_camera": bool, "pe_pick": bool}
ROBOT_STATE = "robot.state"            # {"busy": bool, "done": bool, "error": bool}
SAFETY_STATE = "safety.state"          # {"warn_free", "prot_free", "lidar_ok"} (stage 6)
VISION_RESULT = "vision.result"        # see ai/vision_service.py
VISION_HEARTBEAT = "vision.heartbeat"  # {"counter": int}
SIM_STATS = "sim.stats"                # ground-truth sorting statistics (supervisor)
HMI_CMD = "hmi.cmd"                    # web panel: {"button": "start"|"stop"|"reset"}
                                       #         or {"estop": bool} (virtual E-Stop pressed)

# ---- bridge -> Webots / vision -----------------------------------------
CMD_CONVEYOR = "cmd.conveyor"          # {"run": bool, "speed_percent": float}
CMD_ROBOT = "cmd.robot"                # {"pick": bool, "speed_factor": float}
CMD_INSPECT = "cmd.inspect"            # {"part": int} part reached the camera photo eye
PLC_STATUS = "plc.status"              # PLC outputs + quality + latest sim data (web panel)

# ---- camera -------------------------------------------------------------
FRAME = "frame"                        # [topic, {"seq", "time", "width", "height"}, jpeg]


def encode(topic: str, payload: dict[str, Any], blob: bytes | None = None) -> list[bytes]:
    """Build a multipart message."""
    parts = [topic.encode(), json.dumps(payload, separators=(",", ":")).encode()]
    if blob is not None:
        parts.append(blob)
    return parts


def decode(parts: list[bytes]) -> tuple[str, dict[str, Any], bytes | None]:
    """Split a multipart message into (topic, payload, optional blob)."""
    topic = parts[0].decode()
    payload = json.loads(parts[1]) if len(parts) > 1 and parts[1] else {}
    blob = parts[2] if len(parts) > 2 else None
    return topic, payload, blob
