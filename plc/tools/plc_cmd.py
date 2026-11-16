"""Press panel buttons from the command line (until the web panel exists).

Usage (from the repository root, password in the environment)::

    python plc/tools/plc_cmd.py reset start     # buttons are pressed in this order
    python plc/tools/plc_cmd.py stop
    python plc/tools/plc_cmd.py status

Buttons: start, stop, reset, manualpick. The PLC clears each pulse itself.
"""

from __future__ import annotations

import asyncio
import logging
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO_ROOT))
sys.path.insert(0, str(REPO_ROOT / "webots" / "lib"))

from bridge.plc_client import PlcClient  # noqa: E402
from sim_config import load_config  # noqa: E402

BUTTONS = {"start": "Start", "stop": "Stop", "reset": "Reset", "manualpick": "ManualPick"}
STATUS_TAGS = ("Status.StateText", "Status.ReadyToStart", "Status.ActiveAlarms",
               "Comm.BridgeOk", "Vision.ServiceOk", "Vision.OkCount", "Vision.NokCount",
               "Robot.PickCount", "Vision.QueueCount", "Vision.IgnoredPickEdges",
               "Conveyor.SpeedPercent")


async def main(args: list[str]) -> int:
    logging.basicConfig(level=logging.WARNING)
    logging.getLogger("asyncua").setLevel(logging.ERROR)
    if not args or any(a not in (*BUTTONS, "status") for a in args):
        print(__doc__)
        return 1
    async with PlcClient(load_config()["opcua"]) as plc:
        for arg in args:
            if arg != "status":
                await plc.write(f"Cell.Hmi.{BUTTONS[arg]}", True)
                print(f"pressed {arg}")
                await asyncio.sleep(0.3)
        for tag in STATUS_TAGS:
            print(f"  {tag:<24} {await plc.read('Cell.' + tag)}")
        latched = [i for i in range(1, 7) if await plc.read(f"Cell.Alarms[{i}].Latched")]
        print(f"  {'latched alarms':<24} {latched or '-'}   (see docs/alarm_list.md)")
    return 0


if __name__ == "__main__":
    sys.exit(asyncio.run(main([a.lower() for a in sys.argv[1:]])))
