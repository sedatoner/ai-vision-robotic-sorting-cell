"""Pick the detection that belongs to the inspected part (pure Python).

When the bridge asks for an inspection, the part has just reached the
camera photo eye, which lies on the camera's optical axis. So the
relevant part is the detection whose box centre is closest to the image
centre. Other parts at the image edge are ignored; they get their own
inspection when they reach the photo eye.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass

NO_PART = -1      # class id sent to the PLC when nothing was detected


@dataclass(frozen=True)
class Box:
    cls: int
    conf: float
    x0: float
    y0: float
    x1: float
    y1: float

    @property
    def centre(self) -> tuple[float, float]:
        return (self.x0 + self.x1) / 2, (self.y0 + self.y1) / 2

    def as_dict(self) -> dict:
        return {k: (round(v, 1) if isinstance(v, float) and k != "conf" else v)
                for k, v in asdict(self).items()} | {"conf": round(self.conf, 4)}


def select_part(boxes: list[Box], width: int, height: int) -> Box | None:
    """The detection nearest to the image centre, or None."""
    if not boxes:
        return None
    cx, cy = width / 2, height / 2
    return min(boxes, key=lambda b: math.hypot(b.centre[0] - cx, b.centre[1] - cy))
