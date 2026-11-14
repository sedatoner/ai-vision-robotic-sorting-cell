"""Cell supervisor: spawns random products on the conveyor and cleans up the bins.

This controller is part of the *simulated world* (it plays the role of the
upstream production line), not of the control system. It never makes control
decisions - the conveyor/robot logic belongs to the PLC.
"""

from __future__ import annotations

import math
import random
import sys
from dataclasses import dataclass
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "lib"))

from controller import Node, Supervisor  # noqa: E402  (Webots module)

from product_factory import ProductSpec, random_spec, to_proto_string  # noqa: E402
from sim_config import load_config, setup_logging  # noqa: E402

log = setup_logging("cell_supervisor")


@dataclass
class TrackedProduct:
    """A product currently in the world."""

    spec: ProductSpec
    node: Node
    removable_since: float | None = None   # sim time when it reached a bin


class CellSupervisor:
    """Spawns products at random intervals and deletes them once they are in a bin."""

    def __init__(self) -> None:
        self.robot = Supervisor()
        self.time_step = int(self.robot.getBasicTimeStep())
        cfg = load_config()
        self.p_cfg = cfg["products"]
        self.belt_top_z = cfg["layout"]["belt_top_z"]
        self.rng = random.Random(self.p_cfg["seed"])
        self.root_children = self.robot.getRoot().getField("children")
        self.products: list[TrackedProduct] = []
        self.next_id = 1
        self.next_spawn_time = 1.0
        self.stats = {"spawned": 0, "ok": 0, "nok": 0}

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
        self.stats["spawned"] += 1
        self.stats["ok" if spec.is_ok else "nok"] += 1
        log.info("Spawned %s (defect=%s) | totals %s", spec.node_name, spec.defect or "none", self.stats)

    def _schedule_next_spawn(self, now: float) -> None:
        low, high = self.p_cfg["spawn_interval_s"]
        self.next_spawn_time = now + self.rng.uniform(low, high)

    # ---------------------------------------------------------------- cleanup
    def _cleanup(self, now: float) -> None:
        """Delete products that have been lying in a bin / past the belt end long enough."""
        keep: list[TrackedProduct] = []
        for product in self.products:
            x, _, z = product.node.getPosition()
            out_of_line = z < self.p_cfg["fallen_z"] or x > self.p_cfg["despawn_x"]
            if out_of_line and product.removable_since is None:
                product.removable_since = now
            if (product.removable_since is not None
                    and now - product.removable_since > self.p_cfg["despawn_delay_s"]):
                product.node.remove()
                log.debug("Removed %s", product.spec.node_name)
                continue
            keep.append(product)
        self.products = keep

    # ------------------------------------------------------------------- main
    def run(self) -> None:
        log.info("Cell supervisor started (time step %d ms)", self.time_step)
        while self.robot.step(self.time_step) != -1:
            now = self.robot.getTime()
            self._cleanup(now)
            if now >= self.next_spawn_time:
                if len(self.products) < self.p_cfg["max_products"] and self._spawn_area_clear():
                    self._spawn()
                self._schedule_next_spawn(now)


if __name__ == "__main__":
    CellSupervisor().run()
