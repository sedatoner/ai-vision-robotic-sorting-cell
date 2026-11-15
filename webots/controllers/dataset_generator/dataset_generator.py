"""Synthetic YOLO dataset generator (runs in webots/worlds/dataset_gen.wbt).

The vision station is a Supervisor in that world. For every image it:

1. removes the previous products,
2. randomises the lighting (station lamp, a "sun" light, background light),
3. spawns 0-2 random products (pose, colour, defect type and size come from
   ``product_factory``) fully inside the camera view,
4. lets physics settle for a few steps,
5. saves the camera image and writes one YOLO label line per product.

Labels are computed by projecting each product's 3D box through the camera
model (``ai/datagen/camera_model.py``) using the poses read back from the
simulation - so they are exact and need no manual annotation.

Output: ``<dataset.output_dir>/images/<split>/img_00000.jpg`` and
``labels/<split>/img_00000.txt`` plus ``data.yaml``.
"""

from __future__ import annotations

import math
import random
import sys
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(REPO_ROOT / "webots" / "lib"))
sys.path.insert(0, str(REPO_ROOT / "ai"))

from controller import Supervisor  # noqa: E402  (Webots module)

from datagen.camera_model import (  # noqa: E402
    PinholeCamera, project_box, rotation_matrix, yaw_rotation)
from datagen.yolo_dataset import (  # noqa: E402
    SPLITS, assign_split, box_inside, class_id, data_yaml_text, label_line,
    plan_layout, to_yolo)
from product_factory import random_spec, to_proto_string  # noqa: E402
from sim_config import load_config, setup_logging  # noqa: E402

log = setup_logging("dataset")


class DatasetGenerator:
    """Owns the Webots handles and produces one labelled image per call."""

    def __init__(self) -> None:
        cfg = load_config()
        self.ds = cfg["dataset"]
        self.layout = cfg["layout"]
        # Product settings with the dataset overrides (class balance, colour)
        self.product_cfg = {**cfg["products"],
                            "defect_probability": self.ds["defect_probability"],
                            "color_jitter": self.ds["color_jitter"]}
        self.rng = random.Random(self.ds["seed"])
        self.out_dir = REPO_ROOT / self.ds["output_dir"]

        self.sv = Supervisor()
        self.time_step = int(self.sv.getBasicTimeStep())
        self.camera = self.sv.getDevice("camera")
        self.camera.enable(self.time_step)
        self.model = PinholeCamera(self.camera.getWidth(), self.camera.getHeight(),
                                   self.camera.getFov())

        station = self.sv.getSelf()
        self.camera_node = station.getFromProtoDef("CAMERA")
        if self.camera_node is None:
            raise RuntimeError("DEF CAMERA not found in VisionStation.proto")
        self.lamp_intensity = station.getField("lampIntensity")
        self.lamp_location = station.getField("lampLocation")
        self.sun = self.sv.getFromDef("DR_SUN")
        self.background_light = self.sv.getFromDef("BG_LIGHT")
        self.root_children = self.sv.getRoot().getField("children")

        self.products: list = []          # spawned Webots nodes
        self.next_product_id = 1
        self.cam_pos = None
        self.cam_rot = None

    # ------------------------------------------------------------------ setup
    def prepare_output(self) -> bool:
        """Create the folder tree; refuse to mix with an existing dataset."""
        if (self.out_dir / "images").exists() and any((self.out_dir / "images").rglob("*.jpg")):
            log.error("%s already contains images. Delete or rename it to generate "
                      "a new dataset.", self.out_dir)
            return False
        for kind in ("images", "labels"):
            for split in SPLITS:
                (self.out_dir / kind / split).mkdir(parents=True, exist_ok=True)
        return True

    def step(self, count: int = 1) -> bool:
        for _ in range(count):
            if self.sv.step(self.time_step) == -1:
                return False
        return True

    def read_camera_pose(self) -> None:
        self.cam_pos = self.camera_node.getPosition()
        self.cam_rot = rotation_matrix(self.camera_node.getOrientation())
        log.info("Camera %dx%d, FOV %.2f rad, f=%.1f px, position %s",
                 self.model.width, self.model.height, self.model.fov,
                 self.model.focal_px, [round(c, 3) for c in self.cam_pos])

    # ------------------------------------------------------- randomisation
    def randomize_lighting(self) -> None:
        r = self.ds["randomize"]
        rng = self.rng
        self.lamp_intensity.setSFFloat(rng.uniform(*r["lamp_intensity"]))
        off = r["lamp_offset_xy"]
        self.lamp_location.setSFVec3f([rng.uniform(-off, off), rng.uniform(-off, off),
                                       rng.uniform(*r["lamp_height"])])
        if self.sun is not None:
            tilt = math.radians(rng.uniform(*r["sun_tilt_deg"]))
            azimuth = rng.uniform(-math.pi, math.pi)
            self.sun.getField("direction").setSFVec3f(
                [math.sin(tilt) * math.cos(azimuth), math.sin(tilt) * math.sin(azimuth),
                 -math.cos(tilt)])
            self.sun.getField("intensity").setSFFloat(rng.uniform(*r["sun_intensity"]))
        if self.background_light is not None:
            field = self.background_light.getField("luminosity")
            if field is not None:
                field.setSFFloat(rng.uniform(*r["background_luminosity"]))

    def _pose_fits(self, x: float, y: float, yaw: float) -> bool:
        box = project_box(self.model, self.cam_pos, self.cam_rot,
                          (x, y, self.layout["belt_top_z"]), yaw_rotation(yaw),
                          self.ds["product_box_m"])
        return box_inside(box, self.model.width, self.model.height,
                          self.ds["edge_margin_px"])

    def spawn_products(self) -> list:
        """Spawn 0-2 products; returns their ProductSpecs (same order as nodes)."""
        for node in self.products:
            node.remove()
        self.products = []

        if self.rng.random() < self.ds["empty_frame_probability"]:
            return []
        weights = self.ds["products_per_image_weights"]
        count = self.rng.choices(range(1, len(weights) + 1), weights=weights, k=1)[0]
        cx, dx, dy = self.layout["camera_x"], self.ds["placement_x_range"], self.ds["placement_y_range"]
        poses = plan_layout(self.rng, count, (cx - dx, cx + dx), (-dy, dy),
                            self.ds["min_product_distance"], self._pose_fits)

        specs = []
        z = self.layout["belt_top_z"] + 0.002
        for x, y, yaw in poses:
            spec = random_spec(self.next_product_id, self.rng, self.product_cfg)
            self.next_product_id += 1
            self.root_children.importMFNodeFromString(-1, to_proto_string(spec, x, y, z, yaw))
            self.products.append(self.root_children.getMFNode(-1))
            specs.append(spec)
        return specs

    # --------------------------------------------------------------- output
    def labels_for(self, specs: list) -> list[str]:
        lines = []
        for spec, node in zip(specs, self.products):
            box = project_box(self.model, self.cam_pos, self.cam_rot, node.getPosition(),
                              rotation_matrix(node.getOrientation()), self.ds["product_box_m"])
            if not box_inside(box, self.model.width, self.model.height):
                log.warning("%s moved partly out of view; box clipped", spec.node_name)
            lines.append(label_line(class_id(spec.defect),
                                    to_yolo(box, self.model.width, self.model.height)))
        return lines

    def run(self) -> None:
        if not self.prepare_output() or not self.step():
            return
        self.read_camera_pose()
        total = self.ds["num_images"]
        counts = {s: 0 for s in SPLITS}
        log.info("Generating %d images into %s", total, self.out_dir)

        for index in range(total):
            self.randomize_lighting()
            specs = self.spawn_products()
            if not self.step(self.ds["settle_steps"]):
                return
            split = assign_split(self.rng, self.ds["split_ratios"])
            name = f"img_{index:05d}"
            image_path = self.out_dir / "images" / split / f"{name}.jpg"
            if self.camera.saveImage(str(image_path), self.ds["jpeg_quality"]) != 0:
                log.error("Could not save %s", image_path)
                return
            label_path = self.out_dir / "labels" / split / f"{name}.txt"
            lines = self.labels_for(specs)
            label_path.write_text("\n".join(lines) + ("\n" if lines else ""), encoding="utf-8")
            counts[split] += 1
            if (index + 1) % 100 == 0:
                log.info("%d / %d images (%s)", index + 1, total, counts)

        (self.out_dir / "data.yaml").write_text(data_yaml_text(), encoding="utf-8")
        log.info("Done: %s. Next: python ai/package_dataset.py", counts)
        self.sv.simulationSetMode(Supervisor.SIMULATION_MODE_PAUSE)


if __name__ == "__main__":
    DatasetGenerator().run()
