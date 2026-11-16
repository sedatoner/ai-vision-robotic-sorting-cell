"""Cell supervisor: the simulated world around the control system.

* Spawns random products on the conveyor (the upstream production line).
* Removes products once they lie in a bin and records where each one went
  against its true defect (``sim.stats``: end-to-end sorting accuracy).
* Robot stub (stage 4 only, ``bridge.stubs.robot``): when the PLC sends
  PickCmd, the part at the pick position is moved into the reject bin and
  Busy/Done are reported back, so the whole chain can be tested before the
  UR5e is connected in stage 5.

It never makes control decisions; those belong to the PLC.
"""

from __future__ import annotations

import math
import random
import sys
import time
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "lib"))
sys.path.insert(0, str(Path(__file__).resolve().parents[3]))   # repo root (bridge.protocol)

from controller import Node, Supervisor  # noqa: E402  (Webots module)

from bridge.protocol import CMD_ROBOT, ROBOT_STATE, SIM_STATS  # noqa: E402
from product_factory import ProductSpec, random_spec, to_proto_string  # noqa: E402
from sim_config import load_config, setup_logging  # noqa: E402
from sim_link import SimLink  # noqa: E402
from sorting_stats import SortingStats, destination  # noqa: E402

log = setup_logging("cell_supervisor")


@dataclass
class TrackedProduct:
    """A product currently in the world."""

    spec: ProductSpec
    node: Node
    removable_since: float | None = None   # sim time when it reached a bin


class RobotStub:
    """Stand-in for the UR5e: PickCmd -> Busy -> part moved to reject bin -> Done."""

    def __init__(self, supervisor: "CellSupervisor", cfg: dict) -> None:
        self.sv = supervisor
        self.cfg = cfg
        self.busy = False
        self.done = False
        self.finish_at = 0.0
        self.target: TrackedProduct | None = None

    def _part_at_pick(self) -> TrackedProduct | None:
        low, high = self.cfg["pick_zone_x"]
        candidates = [p for p in self.sv.products
                      if low <= p.node.getPosition()[0] <= high
                      and p.node.getPosition()[2] > self.sv.p_cfg["fallen_z"]]
        return min(candidates, key=lambda p: abs(p.node.getPosition()[0] - (low + high) / 2),
                   default=None)

    def update(self, cmd: dict | None, now: float) -> None:
        pick = bool(cmd and cmd.get("pick"))
        if pick and not self.busy and not self.done:
            self.busy = True
            self.finish_at = now + self.cfg["pick_duration_s"]
            self.target = self._part_at_pick()
            log.info("Robot stub: pick %s", self.target.spec.node_name if self.target else "(nothing)")
        if self.busy and now >= self.finish_at:
            if self.target is not None:
                node = self.target.node
                node.getField("translation").setSFVec3f(list(self.cfg["reject_drop_xyz"]))
                node.resetPhysics()
            self.busy, self.done, self.target = False, True, None
        if self.done and not pick:
            self.done = False                    # handshake complete

    @property
    def state(self) -> dict:
        return {"busy": self.busy, "done": self.done, "error": False}


class CellSupervisor:
    """Spawns products, cleans up the bins, keeps the ground-truth statistics."""

    def __init__(self) -> None:
        self.robot = Supervisor()
        self.time_step = int(self.robot.getBasicTimeStep())
        cfg = load_config()
        self.p_cfg = cfg["products"]
        self.belt_top_z = cfg["layout"]["belt_top_z"]
        self.reject_bin_xy = tuple(cfg["robot_stub"]["reject_drop_xyz"][:2])
        self.belt_end_x = cfg["layout"]["belt_length"] / 2
        self.rng = random.Random(self.p_cfg["seed"])
        self.root_children = self.robot.getRoot().getField("children")
        self.products: list[TrackedProduct] = []
        self.next_id = 1
        self.next_spawn_time = 1.0
        self.spawned = {"total": 0, "ok": 0, "nok": 0}
        self.stats = SortingStats()

        self.state_period = cfg["link"]["state_period_s"]
        self.link = SimLink(cfg["link"], subscribe=(CMD_ROBOT,))
        self.robot_stub = RobotStub(self, cfg["robot_stub"]) if cfg["bridge"]["stubs"]["robot"] else None

    # ------------------------------------------------------------------ spawn
    def _spawn_area_clear(self) -> bool:
        """True if no product is still near the spawn point (belt stopped / slow)."""
        clearance = self.p_cfg["spawn_clearance_m"]
        for product in self.products:
            x, _, z = product.node.getPosition()
            if abs(x - self.p_cfg["spawn_x"]) < clearance and z > self.p_cfg["fallen_z"]:
                return False
        return True

    def _spawn(self) -> None:
        spec = random_spec(self.next_id, self.rng, self.p_cfg)
        y = self.rng.uniform(-self.p_cfg["spawn_y_jitter"], self.p_cfg["spawn_y_jitter"])
        yaw = self.rng.uniform(-math.pi, math.pi)
        node_string = to_proto_string(spec, self.p_cfg["spawn_x"], y, self.belt_top_z + 0.002, yaw)
        self.root_children.importMFNodeFromString(-1, node_string)
        node = self.root_children.getMFNode(-1)
        self.products.append(TrackedProduct(spec, node))
        self.next_id += 1
        self.spawned["total"] += 1
        self.spawned["ok" if spec.is_ok else "nok"] += 1
        log.info("Spawned %s (defect=%s)", spec.node_name, spec.defect or "none")

    def _schedule_next_spawn(self, now: float) -> None:
        low, high = self.p_cfg["spawn_interval_s"]
        self.next_spawn_time = now + self.rng.uniform(low, high)

    # ---------------------------------------------------------------- cleanup
    def _cleanup(self, now: float) -> None:
        """Record where finished products went, then delete them after a delay."""
        keep: list[TrackedProduct] = []
        for product in self.products:
            if product is (self.robot_stub.target if self.robot_stub else None):
                keep.append(product)
                continue
            x, y, z = product.node.getPosition()
            out_of_line = z < self.p_cfg["fallen_z"] or x > self.p_cfg["despawn_x"]
            if out_of_line and product.removable_since is None:
                product.removable_since = now
                where = destination(x, y, self.reject_bin_xy, self.belt_end_x)
                result = self.stats.add(product.spec.is_ok, where)
                level = log.warning if result in ("nok_passed", "ok_rejected", "lost") else log.info
                level("%s (defect=%s) -> %s bin: %s | accuracy %s", product.spec.node_name,
                      product.spec.defect or "none", where, result,
                      f"{self.stats.accuracy:.1%}" if self.stats.accuracy is not None else "-")
                self.link.publish(SIM_STATS, {**self.stats.counts, "spawned": self.spawned})
            if (product.removable_since is not None
                    and now - product.removable_since > self.p_cfg["despawn_delay_s"]):
                product.node.remove()
                continue
            keep.append(product)
        self.products = keep

    # ------------------------------------------------------------------- main
    def run(self) -> None:
        log.info("Cell supervisor started (time step %d ms, robot stub %s)",
                 self.time_step, "ON" if self.robot_stub else "off")
        last_sent = 0.0
        while self.robot.step(self.time_step) != -1:
            now = self.robot.getTime()
            self._cleanup(now)
            if now >= self.next_spawn_time:
                if len(self.products) < self.p_cfg["max_products"] and self._spawn_area_clear():
                    self._spawn()
                self._schedule_next_spawn(now)

            if self.robot_stub is not None:
                self.link.poll()
                previous = self.robot_stub.state
                self.robot_stub.update(self.link.fresh(CMD_ROBOT), now)
                wall = time.monotonic()
                if self.robot_stub.state != previous or wall - last_sent >= self.state_period:
                    self.link.publish(ROBOT_STATE, self.robot_stub.state)
                    last_sent = wall


if __name__ == "__main__":
    CellSupervisor().run()
