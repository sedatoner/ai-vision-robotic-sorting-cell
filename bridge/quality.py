"""Data quality of the PLC values: Good / Stale / Bad (pure Python).

* Bad   - no OPC UA session.
* Stale - connected, but ``Cell.Status.PlcHeartbeat`` has not changed for
          ``stale_after`` seconds (PLC application stopped or hanging).
* Good  - connected and the heartbeat is moving.

The panel shows this next to every value and never presents stale data as
live. The bridge stops the belt and the robot unless the quality is Good.
"""

from __future__ import annotations

import time
from typing import Callable

GOOD, STALE, BAD = "Good", "Stale", "Bad"


class DataQuality:
    def __init__(self, stale_after: float, clock: Callable[[], float] = time.monotonic) -> None:
        self.stale_after = stale_after
        self.clock = clock
        self.connected = False
        self.last_heartbeat: int | None = None
        self.last_change = 0.0

    def set_connected(self, connected: bool) -> None:
        self.connected = connected
        if not connected:
            self.last_heartbeat = None

    def heartbeat(self, value: int) -> None:
        if value != self.last_heartbeat:
            self.last_heartbeat = value
            self.last_change = self.clock()

    @property
    def value(self) -> str:
        if not self.connected:
            return BAD
        if self.last_heartbeat is None or self.clock() - self.last_change > self.stale_after:
            return STALE
        return GOOD
