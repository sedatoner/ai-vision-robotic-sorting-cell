"""YOLO dataset conventions: classes, label lines, splits and product layout.

Label format (one line per object, all values normalised to 0..1)::

    <class_id> <x_center> <y_center> <width> <height>

Classes: the model detects the defect type (4 classes). The PLC only needs
OK / NOK, so every class other than ``ok`` maps to NOK (see ``is_nok``).
Keeping the defect type in the model makes the confusion matrix show which
defect is hard to recognise.
"""

from __future__ import annotations

import math
import random
from typing import Callable, Sequence

from .camera_model import BBox

CLASS_NAMES: tuple[str, ...] = ("ok", "scratch", "color", "missing_pin")
SPLITS: tuple[str, ...] = ("train", "val", "test")


def class_id(defect: str | None) -> int:
    """Map a product defect (None = OK) to its YOLO class id."""
    return CLASS_NAMES.index(defect or "ok")


def is_nok(class_index: int) -> bool:
    """Every class except ``ok`` means the product must be rejected."""
    return CLASS_NAMES[class_index] != "ok"


def clip_box(box: BBox, width: int, height: int) -> BBox:
    u0, v0, u1, v1 = box
    return (max(0.0, u0), max(0.0, v0), min(float(width), u1), min(float(height), v1))


def box_inside(box: BBox, width: int, height: int, margin: float = 0.0) -> bool:
    u0, v0, u1, v1 = box
    return u0 >= margin and v0 >= margin and u1 <= width - margin and v1 <= height - margin


def to_yolo(box: BBox, width: int, height: int) -> tuple[float, float, float, float]:
    """Pixel box -> normalised (cx, cy, w, h), clipped to the image."""
    u0, v0, u1, v1 = clip_box(box, width, height)
    return ((u0 + u1) / 2 / width, (v0 + v1) / 2 / height,
            (u1 - u0) / width, (v1 - v0) / height)


def label_line(cls: int, yolo_box: Sequence[float]) -> str:
    return f"{cls} " + " ".join(f"{v:.6f}" for v in yolo_box)


def assign_split(rng: random.Random, ratios: dict[str, float]) -> str:
    """Draw train/val/test with the given (not necessarily normalised) ratios."""
    names = [s for s in SPLITS if ratios.get(s, 0) > 0]
    return rng.choices(names, weights=[ratios[s] for s in names], k=1)[0]


def plan_layout(rng: random.Random, count: int,
                x_range: tuple[float, float], y_range: tuple[float, float],
                min_distance: float, fits: Callable[[float, float, float], bool],
                max_tries: int = 200) -> list[tuple[float, float, float]]:
    """Random (x, y, yaw) poses that keep ``min_distance`` and satisfy ``fits``.

    ``fits(x, y, yaw)`` lets the caller reject poses whose projected box would
    leave the image. Returns fewer poses than requested if space runs out.
    """
    poses: list[tuple[float, float, float]] = []
    tries = 0
    while len(poses) < count and tries < max_tries:
        tries += 1
        x = rng.uniform(*x_range)
        y = rng.uniform(*y_range)
        yaw = rng.uniform(-math.pi, math.pi)
        if any(math.hypot(x - px, y - py) < min_distance for px, py, _ in poses):
            continue
        if fits(x, y, yaw):
            poses.append((x, y, yaw))
    return poses


def data_yaml_text(dataset_path: str = ".") -> str:
    """Content of the Ultralytics ``data.yaml``."""
    names = "\n".join(f"  {i}: {n}" for i, n in enumerate(CLASS_NAMES))
    return (
        f"path: {dataset_path}\n"
        "train: images/train\n"
        "val: images/val\n"
        "test: images/test\n"
        f"names:\n{names}\n"
    )
