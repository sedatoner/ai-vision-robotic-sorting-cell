"""Automated PLC scenario test over OPC UA (no Webots needed).

The script plays the role of the bridge: it sends the heartbeats, sets the
sensor inputs and presses the panel buttons, then checks the PLC outputs.
This tests the PLC logic AND the OPC UA server configuration in one run.

Usage (PLC application running, from the repository root)::

    $env:CELL_OPCUA_PASSWORD = "<password of the CODESYS device user>"
    python plc/tools/plc_scenario_test.py            # ~1 minute
    python plc/tools/plc_scenario_test.py --long     # + robot timeout (15 s)
    python plc/tools/plc_scenario_test.py --endpoints   # only list server endpoints

Scenarios: docs/test_scenarios.md (section PLC).
"""

from __future__ import annotations

import argparse
import asyncio
import logging
import sys
import time
from pathlib import Path
from typing import Any, Awaitable, Callable

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT))
sys.path.insert(0, str(REPO_ROOT / "webots" / "lib"))

from asyncua import Client  # noqa: E402

from bridge.plc_client import PlcClient  # noqa: E402
from sim_config import load_config  # noqa: E402

log = logging.getLogger("plc_test")

IDLE, RUNNING, PAUSED, FAULT, MANUAL, ESTOP = range(6)
STATE_NAMES = ["Idle", "Running", "Paused", "Fault", "Manual", "EStop"]


class ScenarioRunner:
    """Simulated bridge + assertions."""

    def __init__(self, plc: PlcClient, heartbeat_period: float) -> None:
        self.plc = plc
        self.period = heartbeat_period
        self.bridge_alive = True
        self.vision_alive = True
        self.results: list[tuple[str, bool, str]] = []
        self.result_id = 0
        self._stop = False

    # ------------------------------------------------------------ helpers
    async def heartbeat_loop(self) -> None:
        bridge = await self.plc.read("Cell.Comm.BridgeHeartbeat")
        vision = await self.plc.read("Cell.Vision.Heartbeat")
        while not self._stop:
            if self.bridge_alive:
                bridge += 1
                await self.plc.write("Cell.Comm.BridgeHeartbeat", bridge)
            if self.vision_alive:
                vision += 1
                await self.plc.write("Cell.Vision.Heartbeat", vision)
            await asyncio.sleep(self.period)

    async def expect(self, tag: str, expected: Any, timeout: float = 2.0) -> bool:
        """Wait until ``tag`` equals ``expected``; record the result."""
        deadline = time.monotonic() + timeout
        value = None
        while True:
            value = await self.plc.read(tag)
            ok = (abs(value - expected) < 0.01 if isinstance(expected, float) else value == expected)
            if ok or time.monotonic() > deadline:
                break
            await asyncio.sleep(0.05)
        shown = STATE_NAMES[value] if tag == "Cell.Status.State" and 0 <= value < 6 else value
        want = STATE_NAMES[expected] if tag == "Cell.Status.State" else expected
        self.results.append((f"{tag} == {want}", ok, "" if ok else f"got {shown}"))
        return ok

    async def stays(self, tag: str, expected: Any, duration: float = 0.5) -> bool:
        """Check that ``tag`` keeps ``expected`` for ``duration`` (no unwanted change)."""
        end = time.monotonic() + duration
        while time.monotonic() < end:
            value = await self.plc.read(tag)
            if value != expected:
                self.results.append((f"{tag} stays {expected}", False, f"changed to {value}"))
                return False
            await asyncio.sleep(0.05)
        self.results.append((f"{tag} stays {expected}", True, ""))
        return True

    async def press(self, button: str) -> None:
        await self.plc.write(f"Cell.Hmi.{button}", True)
        await asyncio.sleep(0.15)

    async def part_at_camera(self, cls: int | None, conf: float = 0.0) -> None:
        """Part passes the camera; cls None = no vision result."""
        await self.plc.write("Cell.Conveyor.PhotoEyeCamera", True)
        await asyncio.sleep(0.1)
        if cls is not None:
            await self.plc.write("Cell.Vision.ResultClass", cls)
            await self.plc.write("Cell.Vision.ResultConfidence", conf)
            self.result_id += 1
            await self.plc.write("Cell.Vision.ResultId", self.result_id)
            await asyncio.sleep(0.1)
        await self.plc.write("Cell.Conveyor.PhotoEyeCamera", False)
        await asyncio.sleep(0.1)

    async def robot_completes_pick(self) -> None:
        """Robot side of the handshake: Busy -> Done -> wait PickCmd off -> release."""
        await self.expect("Cell.Robot.PickCmd", True)
        await self.plc.write("Cell.Robot.Busy", True)
        await asyncio.sleep(0.2)
        await self.plc.write("Cell.Robot.Done", True)
        await self.expect("Cell.Robot.PickCmd", False)
        await self.plc.write("Cell.Robot.Busy", False)
        await self.plc.write("Cell.Robot.Done", False)
        await self.plc.write("Cell.Conveyor.PhotoEyePick", False)

    async def reset_and_start(self) -> None:
        await self.press("Reset")
        await self.expect("Cell.Status.State", IDLE)
        await self.press("Start")
        await self.expect("Cell.Status.State", RUNNING)

    # ---------------------------------------------------------- scenarios
    async def s01_startup(self) -> None:
        for tag in ("EStopOk", "WarnFieldFree", "ProtFieldFree", "LidarOk"):
            await self.plc.write(f"Cell.Safety.{tag}", True)
        for tag in ("Robot.Busy", "Robot.Done", "Robot.Error", "Conveyor.PhotoEyeCamera",
                    "Conveyor.PhotoEyePick", "Hmi.ManualMode", "Hmi.JogConveyor"):
            await self.plc.write(f"Cell.{tag}", False)
        self.result_id = await self.plc.read("Cell.Vision.ResultId")
        await asyncio.sleep(0.5)
        await self.press("Reset")
        await self.expect("Cell.Status.State", IDLE)
        await self.expect("Cell.Status.ActiveAlarms", 0)
        await self.expect("Cell.Status.ReadyToStart", True)

    async def s02_start(self) -> None:
        await self.press("Start")
        await self.expect("Cell.Status.State", RUNNING)
        await self.expect("Cell.Conveyor.Run", True)
        await self.expect("Cell.Conveyor.SpeedPercent", 100.0)

    async def s03_warning_field(self) -> None:
        await self.plc.write("Cell.Safety.WarnFieldFree", False)
        await self.expect("Cell.Conveyor.SpeedPercent", 30.0)
        await self.expect("Cell.Robot.SpeedFactor", 0.3)
        await self.expect("Cell.Safety.Zone", 1)
        await self.expect("Cell.Status.State", RUNNING)
        await self.plc.write("Cell.Safety.WarnFieldFree", True)
        await self.expect("Cell.Conveyor.SpeedPercent", 100.0)

    async def s04_nok_sort(self) -> None:
        nok = await self.plc.read("Cell.Vision.NokCount")
        picks = await self.plc.read("Cell.Robot.PickCount")
        await self.part_at_camera(2, 0.95)                      # color defect
        await self.expect("Cell.Vision.LastDecision", 2)
        await self.expect("Cell.Vision.NokCount", nok + 1)
        await self.expect("Cell.Vision.QueueCount", 1)
        await self.plc.write("Cell.Conveyor.PhotoEyePick", True)
        await self.expect("Cell.Conveyor.Run", False)
        await self.robot_completes_pick()
        await self.expect("Cell.Conveyor.Run", True)
        await self.expect("Cell.Robot.PickCount", picks + 1)
        await self.expect("Cell.Vision.QueueCount", 0)

    async def s05_ok_passes(self) -> None:
        await self.part_at_camera(0, 0.97)
        await self.expect("Cell.Vision.LastDecision", 1)
        await self.plc.write("Cell.Conveyor.PhotoEyePick", True)
        await self.stays("Cell.Conveyor.Run", True)
        await self.stays("Cell.Robot.PickCmd", False, 0.2)
        await self.plc.write("Cell.Conveyor.PhotoEyePick", False)

    async def s06_unsure_ok_rejected(self) -> None:
        await self.part_at_camera(0, 0.60)                      # "ok" but only 60 %
        await self.expect("Cell.Vision.LastDecision", 2)
        await self.plc.write("Cell.Conveyor.PhotoEyePick", True)
        await self.robot_completes_pick()

    async def s07_missing_result_rejected(self) -> None:
        missing = await self.plc.read("Cell.Vision.MissingResults")
        await self.part_at_camera(None)
        await self.expect("Cell.Vision.MissingResults", missing + 1)
        await self.plc.write("Cell.Conveyor.PhotoEyePick", True)
        await self.robot_completes_pick()

    async def s08_protective_stop(self) -> None:
        await self.plc.write("Cell.Safety.ProtFieldFree", False)
        await self.expect("Cell.Status.State", FAULT)
        await self.expect("Cell.Conveyor.Run", False)
        await self.expect("Cell.Safety.ProtectiveStop", True)
        await self.expect("Cell.Safety.Zone", 2)
        await self.plc.write("Cell.Safety.ProtFieldFree", True)
        await self.stays("Cell.Status.State", FAULT)            # no restart by itself
        await self.press("Start")                               # Start alone is not enough
        await self.stays("Cell.Status.State", FAULT, 0.3)
        await self.press("Reset")
        await self.expect("Cell.Status.State", IDLE)
        await self.stays("Cell.Conveyor.Run", False, 0.3)       # Reset alone does not start
        await self.stays("Cell.Robot.SpeedFactor", 0.0, 0.3)    # ... and the robot stays frozen
        await self.press("Start")
        await self.expect("Cell.Status.State", RUNNING)
        await self.expect("Cell.Robot.SpeedFactor", 1.0)

    async def s09_estop(self) -> None:
        await self.plc.write("Cell.Safety.EStopOk", False)
        await self.expect("Cell.Status.State", ESTOP)
        await self.expect("Cell.Conveyor.Run", False)
        await self.expect("Cell.Alarms[1].Latched", True)
        await self.plc.write("Cell.Safety.EStopOk", True)
        await self.stays("Cell.Status.State", ESTOP)
        await self.reset_and_start()

    async def s10_bridge_comm_loss(self) -> None:
        self.bridge_alive = False
        await self.expect("Cell.Status.State", FAULT, timeout=2.5)
        await self.expect("Cell.Comm.BridgeOk", False)
        await self.expect("Cell.Conveyor.Run", False)
        await self.expect("Cell.Alarms[3].Latched", True)
        self.bridge_alive = True
        await self.expect("Cell.Comm.BridgeOk", True)
        await self.stays("Cell.Status.State", FAULT)
        await self.reset_and_start()

    async def s11_vision_comm_loss(self) -> None:
        self.vision_alive = False
        await self.expect("Cell.Status.State", FAULT, timeout=3.5)
        await self.expect("Cell.Alarms[4].Latched", True)
        await self.expect("Cell.Vision.ServiceOk", False)
        self.vision_alive = True
        await self.expect("Cell.Vision.ServiceOk", True)
        await self.reset_and_start()

    async def s12_stop_pause(self) -> None:
        await self.press("Stop")
        await self.expect("Cell.Status.State", PAUSED)
        await self.expect("Cell.Conveyor.Run", False)
        await self.press("Start")
        await self.expect("Cell.Status.State", RUNNING)

    async def s13_robot_timeout(self) -> None:
        await self.part_at_camera(1, 0.9)
        await self.plc.write("Cell.Conveyor.PhotoEyePick", True)
        await self.expect("Cell.Robot.PickCmd", True)
        await self.expect("Cell.Status.State", FAULT, timeout=17.0)   # no Done from the robot
        await self.expect("Cell.Alarms[5].Latched", True)
        await self.reset_and_start()
        await self.robot_completes_pick()                              # part is still there

    async def s99_leave_idle(self) -> None:
        await self.press("Stop")
        await self.press("Reset")
        await self.expect("Cell.Status.State", IDLE)

    async def run(self, long: bool) -> bool:
        scenarios: list[Callable[[], Awaitable[None]]] = [
            self.s01_startup, self.s02_start, self.s03_warning_field, self.s04_nok_sort,
            self.s05_ok_passes, self.s06_unsure_ok_rejected, self.s07_missing_result_rejected,
            self.s08_protective_stop, self.s09_estop, self.s10_bridge_comm_loss,
            self.s11_vision_comm_loss, self.s12_stop_pause]
        if long:
            scenarios.append(self.s13_robot_timeout)
        scenarios.append(self.s99_leave_idle)

        heartbeat = asyncio.create_task(self.heartbeat_loop())
        all_ok = True
        try:
            for scenario in scenarios:
                start = len(self.results)
                await scenario()
                passed = all(ok for _, ok, _ in self.results[start:])
                all_ok &= passed
                print(f"{'PASS' if passed else 'FAIL'}  {scenario.__name__}")
                for name, ok, info in self.results[start:]:
                    if not ok:
                        print(f"      x {name}: {info}")
        finally:
            self._stop = True
            await heartbeat
        return all_ok


async def list_endpoints(url: str) -> None:
    endpoints = await Client(url).connect_and_get_server_endpoints()
    for ep in endpoints:
        tokens = ", ".join(t.TokenType.name for t in ep.UserIdentityTokens)
        print(f"{ep.SecurityPolicyUri.split('#')[-1]:<16} {ep.SecurityMode.name:<15} users: {tokens}")


async def main() -> int:
    logging.basicConfig(level=logging.INFO, format="%(levelname)s: %(message)s")
    logging.getLogger("asyncua").setLevel(logging.ERROR)   # library is very chatty at INFO
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--long", action="store_true", help="include the 15 s robot timeout test")
    parser.add_argument("--endpoints", action="store_true", help="only list the server endpoints")
    args = parser.parse_args()
    cfg = load_config()["opcua"]

    if args.endpoints:
        await list_endpoints(cfg["endpoint"])
        return 0
    try:
        async with PlcClient(cfg) as plc:
            ok = await ScenarioRunner(plc, cfg["heartbeat_period_s"]).run(args.long)
    except Exception as error:  # noqa: BLE001 - show a helpful hint for any connect problem
        log.error("%s: %s", type(error).__name__, error)
        log.error("Server endpoints (the configured security policy and 'UserName' must be offered):")
        await list_endpoints(cfg["endpoint"])
        return 2
    print("\nALL SCENARIOS PASSED" if ok else "\nSOME SCENARIOS FAILED")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(asyncio.run(main()))
