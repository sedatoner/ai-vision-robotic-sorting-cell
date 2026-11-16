"""Non-blocking ZeroMQ link used by the Webots controllers.

A controller calls ``poll()`` once per simulation step to collect the newest
command per topic, and ``publish()`` to send its state. Nothing ever blocks
the simulation step. A command older than ``command_timeout_s`` is reported
as missing, so the controller can fall back to a safe state (like a drive
that stops when its fieldbus goes quiet).
"""

from __future__ import annotations

import sys
import time
from pathlib import Path
from typing import Any

import zmq

sys.path.insert(0, str(Path(__file__).resolve().parents[2]))   # repo root -> bridge.protocol

from bridge.protocol import decode, encode  # noqa: E402


class SimLink:
    """PUB to the bridge, SUB to bridge commands (optional topics)."""

    def __init__(self, link_cfg: dict[str, Any], subscribe: tuple[str, ...] = ()) -> None:
        self.cfg = link_cfg
        self.ctx = zmq.Context.instance()
        self.pub = self.ctx.socket(zmq.PUB)
        self.pub.setsockopt(zmq.LINGER, 0)
        self.pub.setsockopt(zmq.SNDHWM, 100)
        self.pub.connect(link_cfg["sim_to_bridge"])
        self.sub = None
        if subscribe:
            self.sub = self.ctx.socket(zmq.SUB)
            self.sub.setsockopt(zmq.LINGER, 0)
            self.sub.connect(link_cfg["bridge_to_sim"])
            for topic in subscribe:
                self.sub.setsockopt_string(zmq.SUBSCRIBE, topic)
        self.latest: dict[str, dict[str, Any]] = {}
        self.received_at: dict[str, float] = {}

    def publish(self, topic: str, payload: dict[str, Any], blob: bytes | None = None) -> None:
        try:
            self.pub.send_multipart(encode(topic, payload, blob), flags=zmq.NOBLOCK)
        except zmq.Again:
            pass                                    # bridge not there / slow: drop

    def poll(self) -> dict[str, dict[str, Any]]:
        """Read all waiting messages; return the newest payload per topic."""
        while self.sub is not None:
            try:
                parts = self.sub.recv_multipart(flags=zmq.NOBLOCK)
            except zmq.Again:
                break
            topic, payload, _ = decode(parts)
            self.latest[topic] = payload
            self.received_at[topic] = time.monotonic()
        return self.latest

    def fresh(self, topic: str) -> dict[str, Any] | None:
        """Newest payload of *topic* if younger than the command timeout."""
        stamp = self.received_at.get(topic)
        if stamp is None or time.monotonic() - stamp > self.cfg["command_timeout_s"]:
            return None
        return self.latest.get(topic)

    def close(self) -> None:
        self.pub.close()
        if self.sub is not None:
            self.sub.close()
