"""Ground-truth sorting statistics (pure Python, used by the cell supervisor).

The simulator knows the true defect of every part. When a part ends up in a
bin, the supervisor compares where it went with what it really was. This
gives an end-to-end check of the whole chain (camera -> YOLO -> PLC ->
robot), independent of the PLC's own counters.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field


def destination(x: float, y: float, reject_bin_xy: tuple[float, float],
                belt_end_x: float, bin_radius: float = 0.35) -> str:
    """Where a part left the line: 'reject', 'ok' or 'floor'."""
    if math.hypot(x - reject_bin_xy[0], y - reject_bin_xy[1]) < bin_radius:
        return "reject"
    if x > belt_end_x:
        return "ok"
    return "floor"


@dataclass
class SortingStats:
    """Confusion counts of the sorting result against the ground truth."""

    counts: dict[str, int] = field(default_factory=lambda: {
        "ok_passed": 0,       # good part -> OK bin            (correct)
        "nok_rejected": 0,    # defective part -> reject bin   (correct)
        "ok_rejected": 0,     # good part -> reject bin        (false reject, scrap cost)
        "nok_passed": 0,      # defective part -> OK bin       (escape, worst case)
        "lost": 0,            # fell on the floor
    })

    def add(self, is_ok: bool, where: str) -> str:
        if where == "floor":
            key = "lost"
        elif where == "ok":
            key = "ok_passed" if is_ok else "nok_passed"
        else:
            key = "ok_rejected" if is_ok else "nok_rejected"
        self.counts[key] += 1
        return key

    @property
    def total(self) -> int:
        return sum(self.counts.values())

    @property
    def accuracy(self) -> float | None:
        sorted_parts = self.total - self.counts["lost"]
        if sorted_parts == 0:
            return None
        return (self.counts["ok_passed"] + self.counts["nok_rejected"]) / sorted_parts
