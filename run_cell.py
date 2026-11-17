"""Start the Python side of the cell: vision service + OPC UA bridge + web panel.

Usage (from the repository root, PLC running, password in the environment)::

    $env:CELL_OPCUA_PASSWORD = "..."
    python run_cell.py

Then start the world webots/worlds/sorting_cell.wbt in Webots (real-time mode)
and open the panel at http://127.0.0.1:8000. Ctrl+C stops all processes.
"""

from __future__ import annotations

import os
import socket
import subprocess
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parent

PROCESSES = {
    "vision": [sys.executable, "-u", "ai/vision_service.py"],
    "bridge": [sys.executable, "-u", "-m", "bridge.main"],
    "web": [sys.executable, "-u", "-m", "web.app"],
}


def ports_in_use() -> list[int]:
    """Local ports of the bridge and the web panel that are already taken."""
    sys.path.insert(0, str(REPO_ROOT / "webots" / "lib"))
    from sim_config import load_config

    cfg = load_config()
    ports = [int(cfg["link"][key].rsplit(":", 1)[1]) for key in ("sim_to_bridge", "bridge_to_sim")]
    ports.append(int(cfg["web"]["port"]))
    busy = []
    for port in ports:
        with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as probe:
            if probe.connect_ex(("127.0.0.1", port)) == 0:
                busy.append(port)
    return busy


def main() -> int:
    if not os.environ.get("CELL_OPCUA_PASSWORD"):
        print("Set the OPC UA password first:  $env:CELL_OPCUA_PASSWORD = \"...\"")
        return 1
    busy = ports_in_use()
    if busy:
        print(f"Port(s) {', '.join(map(str, busy))} already in use - is run_cell.py still running "
              "in another window? Stop it there with Ctrl+C first.")
        return 1
    running = {name: subprocess.Popen(cmd, cwd=REPO_ROOT) for name, cmd in PROCESSES.items()}
    print("Started:", ", ".join(f"{n} (pid {p.pid})" for n, p in running.items()),
          "- Ctrl+C to stop")
    try:
        while True:
            for name, proc in running.items():
                if proc.poll() is not None:
                    print(f"{name} exited with code {proc.returncode} - stopping the others")
                    return proc.returncode or 1
            time.sleep(0.5)
    except KeyboardInterrupt:
        return 0
    finally:
        for proc in running.values():
            if proc.poll() is None:
                proc.terminate()
        for proc in running.values():
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()


if __name__ == "__main__":
    sys.exit(main())
