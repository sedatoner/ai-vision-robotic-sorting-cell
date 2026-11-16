"""Vision station controller: streams the overhead camera as JPEG frames.

The frames are published on the ``camera_frames`` socket (this controller
binds it). The vision service takes the newest frame when the bridge asks
for an inspection; the web panel (stage 7) shows the same stream. The
controller does no image processing itself, so the simulation is never
blocked by YOLO.
"""

from __future__ import annotations

import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "lib"))
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))   # repo root (bridge.protocol)

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import zmq  # noqa: E402
from controller import Robot  # noqa: E402  (Webots module)

from bridge.protocol import FRAME, encode  # noqa: E402
from sim_config import load_config, setup_logging  # noqa: E402

log = setup_logging("vision")


def main() -> None:
    cfg = load_config()
    stream = cfg["camera_stream"]
    robot = Robot()
    time_step = int(robot.getBasicTimeStep())

    camera = robot.getDevice("camera")
    camera.enable(time_step * 2)
    width, height = camera.getWidth(), camera.getHeight()

    pub = zmq.Context.instance().socket(zmq.PUB)
    pub.setsockopt(zmq.LINGER, 0)
    pub.setsockopt(zmq.SNDHWM, 2)            # never queue old frames
    pub.bind(cfg["link"]["camera_frames"])
    log.info("Camera %dx%d, FOV %.2f rad, streaming %d fps on %s",
             width, height, camera.getFov(), stream["fps"], cfg["link"]["camera_frames"])

    period = 1.0 / stream["fps"]
    params = [cv2.IMWRITE_JPEG_QUALITY, stream["jpeg_quality"]]
    seq = 0
    next_frame = 0.0
    while robot.step(time_step) != -1:
        now = time.monotonic()
        if now < next_frame:
            continue
        next_frame = now + period
        raw = camera.getImage()
        if not raw:
            continue
        bgra = np.frombuffer(raw, dtype=np.uint8).reshape(height, width, 4)
        ok, jpeg = cv2.imencode(".jpg", bgra[:, :, :3], params)
        if not ok:
            continue
        seq += 1
        meta = {"seq": seq, "sim_time": round(robot.getTime(), 3),
                "width": width, "height": height}
        try:
            pub.send_multipart(encode(FRAME, meta, jpeg.tobytes()), flags=zmq.NOBLOCK)
        except zmq.Again:
            pass


if __name__ == "__main__":
    main()
