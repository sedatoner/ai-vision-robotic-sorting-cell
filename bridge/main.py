"""OPC UA bridge between the Webots simulation, the vision service and the PLC.

Data flow::

    Webots controllers --ZeroMQ--> bridge --OPC UA write--> PLC inputs
    vision service     --ZeroMQ--> bridge --OPC UA write--> Cell.Vision.*
    PLC outputs --OPC UA subscription--> bridge --ZeroMQ--> Webots commands

What the bridge does:

* One OPC UA session with automatic reconnect.
* Heartbeat to the PLC every ``opcua.heartbeat_period_s``.
* Writes only changed input values, every ``bridge.cycle_s``.
* Sends ``cmd.inspect`` to the vision service on the rising edge of the camera
  photo eye. The result is written as class + confidence first and
  ``ResultId`` + 1 last (handshake, see docs/tag_list.md).
* Data quality Good / Stale / Bad (bridge/quality.py). When it is not Good,
  stop commands are sent to the simulation.
* Web panel (stage 7): button messages (``hmi.cmd``) become PLC pulses
  (``Cell.Hmi.*``); a button older than ``hmi_max_age_s`` is dropped, so a
  click made while the PLC was unreachable can never start the cell later.
  The virtual E-Stop is held here and written as ``Cell.Safety.EStopOk``.
  ``plc.status`` carries the PLC outputs plus the latest simulation data.

The bridge makes no control decisions; it only moves data.

Usage (from the repository root, PLC running):  python -m bridge.main
"""

from __future__ import annotations

import asyncio
import logging
import sys
import time
from pathlib import Path
from typing import Any

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "webots" / "lib"))

import zmq  # noqa: E402
import zmq.asyncio  # noqa: E402

from bridge import protocol as p  # noqa: E402
from bridge.plc_client import PlcClient  # noqa: E402
from bridge.quality import GOOD, DataQuality  # noqa: E402
from bridge.signal_map import (ALARM_TAGS, OUTPUT_TAGS, changed, hmi_write,  # noqa: E402
                               plc_inputs, rising, sim_commands)
from sim_config import load_config, setup_logging  # noqa: E402

log = setup_logging("bridge")


class Bridge:
    def __init__(self, cfg: dict[str, Any]) -> None:
        self.cfg = cfg
        self.b_cfg = cfg["bridge"]
        self.quality = DataQuality(self.b_cfg["stale_after_s"])
        self.plc_out: dict[str, Any] = {}
        self.sim: dict[str, dict[str, Any]] = {}       # newest message per topic
        self.sim_seen: dict[str, float] = {}
        self.vision_queue: asyncio.Queue[dict[str, Any]] = asyncio.Queue()
        self.vision_heartbeat: int | None = None
        self.inspection_part = 0
        self.last_pe_camera = False
        self.estop_ok = bool(self.b_cfg["estop_ok"])    # virtual E-Stop (web panel)
        self.hmi_queue: asyncio.Queue[tuple[float, dict[str, bool]]] = asyncio.Queue()
        self.last_vision: dict[str, Any] | None = None

        ctx = zmq.asyncio.Context.instance()
        self.sub = ctx.socket(zmq.SUB)
        self.sub.bind(cfg["link"]["sim_to_bridge"])
        for topic in (p.CONVEYOR_STATE, p.ROBOT_STATE, p.SAFETY_STATE, p.VISION_RESULT,
                      p.VISION_HEARTBEAT, p.SIM_STATS, p.HMI_CMD):
            self.sub.setsockopt_string(zmq.SUBSCRIBE, topic)
        self.pub = ctx.socket(zmq.PUB)
        self.pub.setsockopt(zmq.LINGER, 0)
        self.pub.bind(cfg["link"]["bridge_to_sim"])

    # ------------------------------------------------------------ simulation side
    async def receive_sim(self) -> None:
        """Collect simulation / vision messages (runs even without a PLC)."""
        while True:
            topic, payload, _ = p.decode(await self.sub.recv_multipart())
            self.sim[topic] = payload
            self.sim_seen[topic] = time.monotonic()
            if topic == p.CONVEYOR_STATE:
                pe_camera = bool(payload.get("pe_camera"))
                if rising(self.last_pe_camera, pe_camera):
                    self.inspection_part += 1
                    await self.publish(p.CMD_INSPECT, {"part": self.inspection_part})
                self.last_pe_camera = pe_camera
            elif topic == p.VISION_RESULT:
                self.last_vision = payload
                await self.vision_queue.put(payload)
            elif topic == p.HMI_CMD:
                self.on_hmi(payload)
            elif topic == p.VISION_HEARTBEAT:
                self.vision_heartbeat = payload["counter"]
            elif topic == p.SIM_STATS:
                log.info("Sorting vs ground truth: %s", payload)

    def on_hmi(self, command: dict[str, Any]) -> None:
        if "estop" in command:
            pressed = bool(command["estop"])
            if pressed == self.estop_ok:
                log.warning("Virtual E-Stop %s (web panel)", "PRESSED" if pressed else "released")
            self.estop_ok = not pressed
            return
        write = hmi_write(command)
        if write is None:
            log.warning("Unknown panel command ignored: %s", command)
            return
        log.info("Panel button: %s", command["button"])
        self.hmi_queue.put_nowait((time.monotonic(), write))

    async def publish(self, topic: str, payload: dict[str, Any]) -> None:
        await self.pub.send_multipart(p.encode(topic, payload))

    def fresh(self, topic: str, max_age: float = 1.0) -> dict[str, Any] | None:
        seen = self.sim_seen.get(topic)
        return self.sim.get(topic) if seen and time.monotonic() - seen < max_age else None

    async def send_commands(self) -> None:
        """PLC outputs -> Webots, plus a status message for the web panel."""
        last_quality = None
        while True:
            quality = self.quality.value
            if quality != last_quality:
                (log.info if quality == GOOD else log.warning)("PLC data quality: %s", quality)
                last_quality = quality
            conveyor, robot = sim_commands(self.plc_out, quality)
            await self.publish(p.CMD_CONVEYOR, conveyor)
            await self.publish(p.CMD_ROBOT, robot)
            await self.publish(p.PLC_STATUS, self.panel_status(quality))
            await asyncio.sleep(self.b_cfg["command_period_s"])

    def panel_status(self, quality: str) -> dict[str, Any]:
        """Everything the web panel shows, in one message."""
        return {
            "quality": quality,
            "plc": {tag.removeprefix("Cell."): value for tag, value in self.plc_out.items()},
            "estop_pressed": not self.estop_ok,
            "stubs": self.b_cfg["stubs"],
            "vision": self.last_vision,
            "safety": self.fresh(p.SAFETY_STATE),
            "robot": self.fresh(p.ROBOT_STATE),
            "conveyor": self.fresh(p.CONVEYOR_STATE),
            "stats": self.sim.get(p.SIM_STATS),
        }

    # ------------------------------------------------------------------ PLC side
    def on_plc_change(self, tag: str, value: Any) -> None:
        if tag == "Cell.Status.State" and value != self.plc_out.get(tag):
            log.info("PLC state -> %s", value)
        self.plc_out[tag] = value
        if tag == "Cell.Status.PlcHeartbeat":
            self.quality.heartbeat(value)

    async def plc_session(self, plc: PlcClient) -> None:
        """One connected session: subscription, heartbeat, inputs, vision results."""
        self.plc_out.clear()
        await plc.subscribe(OUTPUT_TAGS + ALARM_TAGS, self.on_plc_change, period_ms=50)
        self.quality.set_connected(True)
        result_id = await plc.read("Cell.Vision.ResultId")
        heartbeat = await plc.read("Cell.Comm.BridgeHeartbeat")
        written: dict[str, Any] = {}
        written_vision_hb: int | None = None
        hb_period = self.cfg["opcua"]["heartbeat_period_s"]
        next_hb = 0.0
        stubs = self.b_cfg["stubs"]
        while not self.hmi_queue.empty():
            self.hmi_queue.get_nowait()             # clicks from before this session
        log.info("Session running (stubs: %s)", ", ".join(k for k, v in stubs.items() if v) or "none")

        while True:
            now = time.monotonic()
            if now >= next_hb:
                heartbeat += 1
                await plc.write("Cell.Comm.BridgeHeartbeat", heartbeat)
                next_hb = now + hb_period

            desired = plc_inputs(self.fresh(p.CONVEYOR_STATE), self.fresh(p.ROBOT_STATE),
                                 self.fresh(p.SAFETY_STATE), stubs, self.estop_ok)
            delta = changed(desired, written)
            if delta:
                await plc.write_many(delta)
                written.update(delta)

            if self.vision_heartbeat is not None and self.vision_heartbeat != written_vision_hb:
                await plc.write("Cell.Vision.Heartbeat", self.vision_heartbeat)
                written_vision_hb = self.vision_heartbeat

            while not self.hmi_queue.empty():
                stamp, write = self.hmi_queue.get_nowait()
                if now - stamp <= self.b_cfg["hmi_max_age_s"]:
                    await plc.write_many(write)

            while not self.vision_queue.empty():
                result = self.vision_queue.get_nowait()
                result_id += 1
                await plc.write_many({"Cell.Vision.ResultClass": result["cls"],
                                      "Cell.Vision.ResultConfidence": result["conf"],
                                      "Cell.Vision.ResultId": result_id})   # last = handshake
            await asyncio.sleep(self.b_cfg["cycle_s"])

    async def plc_loop(self) -> None:
        """Connect, run the session, reconnect after any error."""
        while True:
            try:
                async with PlcClient(self.cfg["opcua"]) as plc:
                    await self.plc_session(plc)
            except asyncio.CancelledError:
                raise
            except Exception as error:  # noqa: BLE001 - any failure -> reconnect
                log.error("PLC connection lost: %s: %s", type(error).__name__, error)
            self.quality.set_connected(False)
            self.plc_out.clear()
            await asyncio.sleep(self.b_cfg["reconnect_delay_s"])

    async def run(self) -> None:
        log.info("Bridge started: sim %s, PLC %s", self.cfg["link"]["sim_to_bridge"],
                 self.cfg["opcua"]["endpoint"])
        await asyncio.gather(self.receive_sim(), self.send_commands(), self.plc_loop())


def main() -> None:
    logging.getLogger("asyncua").setLevel(logging.ERROR)
    if sys.platform == "win32":     # pyzmq's asyncio support needs the selector loop on Windows
        asyncio.set_event_loop_policy(asyncio.WindowsSelectorEventLoopPolicy())
    try:
        asyncio.run(Bridge(load_config()).run())
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
