"""Camera frames for the web panel (pure Python, tests/test_web.py).

* ``FrameBuffer`` keeps the last few JPEG frames by sequence number, so the
  frame that YOLO actually inspected (``vision.result.frame_seq``) can be found
  again after the result arrives.
* ``annotate`` draws the detection boxes on that frame: green = ok,
  red = defect class.
"""

from __future__ import annotations

import threading
import time
from collections import OrderedDict
from typing import Sequence

import cv2
import numpy as np

GREEN, RED = (60, 180, 60), (40, 40, 220)        # BGR


class FrameBuffer:
    """Thread-safe ring buffer of JPEG frames keyed by sequence number."""

    def __init__(self, size: int) -> None:
        self.size = size
        self._frames: OrderedDict[int, bytes] = OrderedDict()
        self._lock = threading.Lock()
        self.latest_seq: int | None = None
        self.latest_time: float | None = None       # time.monotonic() of the newest frame

    def add(self, seq: int, jpeg: bytes) -> None:
        with self._lock:
            self._frames[seq] = jpeg
            while len(self._frames) > self.size:
                self._frames.popitem(last=False)
            self.latest_seq, self.latest_time = seq, time.monotonic()

    def get(self, seq: int) -> bytes | None:
        with self._lock:
            return self._frames.get(seq)

    def latest(self) -> tuple[int | None, bytes | None]:
        with self._lock:
            if self.latest_seq is None:
                return None, None
            return self.latest_seq, self._frames.get(self.latest_seq)

    def age(self) -> float | None:
        return None if self.latest_time is None else time.monotonic() - self.latest_time


def annotate(jpeg: bytes, boxes: Sequence[dict], class_names: Sequence[str],
             quality: int = 85) -> bytes:
    """Draw YOLO boxes ("cls", "conf", "x0".."y1" in pixels) onto a JPEG frame."""
    image = cv2.imdecode(np.frombuffer(jpeg, np.uint8), cv2.IMREAD_COLOR)
    for box in boxes:
        cls = int(box["cls"])
        name = class_names[cls] if 0 <= cls < len(class_names) else str(cls)
        colour = GREEN if name == "ok" else RED
        p0 = (int(box["x0"]), int(box["y0"]))
        p1 = (int(box["x1"]), int(box["y1"]))
        cv2.rectangle(image, p0, p1, colour, 2)
        text = f"{name} {box['conf']:.2f}"
        (w, h), _ = cv2.getTextSize(text, cv2.FONT_HERSHEY_SIMPLEX, 0.5, 1)
        top = max(p0[1] - h - 6, 0)
        cv2.rectangle(image, (p0[0], top), (p0[0] + w + 6, top + h + 6), colour, -1)
        cv2.putText(image, text, (p0[0] + 3, top + h + 2), cv2.FONT_HERSHEY_SIMPLEX, 0.5,
                    (255, 255, 255), 1, cv2.LINE_AA)
    ok, out = cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, quality])
    if not ok:
        raise ValueError("JPEG encoding failed")
    return out.tobytes()
