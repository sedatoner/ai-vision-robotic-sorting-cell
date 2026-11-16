"""Vision service: YOLO inspection on request.

* Keeps the newest camera frame from the Webots camera stream.
* On ``cmd.inspect`` (sent by the bridge when a part reaches the camera
  photo eye) it runs YOLO on that frame and publishes ``vision.result``:
  the class and confidence of the part nearest the image centre, plus all
  boxes for the web panel. Class -1 means no part was found; the PLC then
  rejects the part (fail-safe).
* Publishes ``vision.heartbeat`` so the PLC can raise "camera / vision
  communication lost" when this process or the camera stream stops.

The service only reports what it sees. The OK/NOK decision, including the
fail-safe confidence rule, is made by the PLC.

Usage (from the repository root):  python ai/vision_service.py
"""

from __future__ import annotations

import logging
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT))
sys.path.insert(0, str(REPO_ROOT / "webots" / "lib"))
sys.path.insert(0, str(REPO_ROOT / "ai"))

import cv2  # noqa: E402
import numpy as np  # noqa: E402
import zmq  # noqa: E402

from bridge.protocol import (CMD_INSPECT, FRAME, VISION_HEARTBEAT,  # noqa: E402
                             VISION_RESULT, decode, encode)
from inspection import NO_PART, Box, select_part  # noqa: E402
from sim_config import load_config, setup_logging  # noqa: E402

log = setup_logging("vision_service")


class VisionService:
    def __init__(self) -> None:
        from ultralytics import YOLO          # slow import: only in the service

        cfg = load_config()
        self.vision = cfg["vision"]
        self.svc = cfg["vision_service"]
        link = cfg["link"]
        self.model = YOLO(str(REPO_ROOT / self.vision["model_path"]))
        self.model.predict(np.zeros((480, 640, 3), np.uint8), device="cpu", verbose=False)  # warm-up

        ctx = zmq.Context.instance()
        self.frames = ctx.socket(zmq.SUB)
        self.frames.setsockopt(zmq.RCVHWM, 2)
        self.frames.setsockopt_string(zmq.SUBSCRIBE, FRAME)
        self.frames.connect(link["camera_frames"])
        self.commands = ctx.socket(zmq.SUB)
        self.commands.setsockopt_string(zmq.SUBSCRIBE, CMD_INSPECT)
        self.commands.connect(link["bridge_to_sim"])
        self.pub = ctx.socket(zmq.PUB)
        self.pub.setsockopt(zmq.LINGER, 0)
        self.pub.connect(link["sim_to_bridge"])

        self.frame: tuple[dict, bytes, float] | None = None   # meta, jpeg, receive time
        self.heartbeat = 0
        self.inspections = 0

    def _drain_frames(self) -> None:
        while True:
            try:
                _, meta, jpeg = decode(self.frames.recv_multipart(flags=zmq.NOBLOCK))
            except zmq.Again:
                return
            self.frame = (meta, jpeg, time.monotonic())

    def _frame_ok(self) -> bool:
        return (self.frame is not None
                and time.monotonic() - self.frame[2] <= self.svc["max_frame_age_s"])

    def inspect(self, part: int) -> dict:
        start = time.perf_counter()
        if not self._frame_ok():
            log.warning("Inspection %d: no recent camera frame", part)
            return {"part": part, "cls": NO_PART, "conf": 0.0, "boxes": [], "frame_seq": None,
                    "error": "no frame"}
        meta, jpeg, _ = self.frame
        image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
        result = self.model.predict(image, conf=self.vision["confidence_threshold"],
                                    iou=self.vision["nms_iou"], device="cpu", verbose=False)[0]
        boxes = [Box(int(c), float(p), *map(float, b)) for c, p, b in
                 zip(result.boxes.cls, result.boxes.conf, result.boxes.xyxy)]
        chosen = select_part(boxes, image.shape[1], image.shape[0])
        names = result.names
        payload = {
            "part": part,
            "cls": chosen.cls if chosen else NO_PART,
            "conf": round(chosen.conf, 4) if chosen else 0.0,
            "label": names[chosen.cls] if chosen else "none",
            "boxes": [b.as_dict() for b in boxes],
            "frame_seq": meta["seq"],
            "inference_ms": round((time.perf_counter() - start) * 1000, 1),
        }
        log.info("Part %d: %s %.2f (%d box(es), %.0f ms)", part, payload["label"],
                 payload["conf"], len(boxes), payload["inference_ms"])
        return payload

    def run(self) -> None:
        log.info("Vision service ready (model %s)", self.vision["model_path"])
        poller = zmq.Poller()
        poller.register(self.frames, zmq.POLLIN)
        poller.register(self.commands, zmq.POLLIN)
        period = self.svc["heartbeat_period_s"]
        next_beat = 0.0
        while True:
            events = dict(poller.poll(timeout=int(period * 1000 / 2)))
            if self.frames in events:
                self._drain_frames()
            if self.commands in events:
                while True:
                    try:
                        _, cmd, _ = decode(self.commands.recv_multipart(flags=zmq.NOBLOCK))
                    except zmq.Again:
                        break
                    self._drain_frames()               # use the newest frame
                    self.pub.send_multipart(encode(VISION_RESULT, self.inspect(cmd["part"])))
            now = time.monotonic()
            if now >= next_beat and self._frame_ok():   # no camera -> no heartbeat
                self.heartbeat += 1
                self.pub.send_multipart(encode(VISION_HEARTBEAT, {"counter": self.heartbeat}))
                next_beat = now + period


if __name__ == "__main__":
    logging.getLogger("ultralytics").setLevel(logging.WARNING)
    try:
        VisionService().run()
    except KeyboardInterrupt:
        pass
