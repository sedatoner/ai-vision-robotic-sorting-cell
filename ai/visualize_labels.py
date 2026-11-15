"""Draw the YOLO labels on a few random dataset images for a visual check.

Usage (from the repository root)::

    python ai/visualize_labels.py --count 12

Writes annotated copies to ``<dataset>/preview/``. Open them and check that
every box sits tightly around a product and the class name is right.
"""

from __future__ import annotations

import argparse
import logging
import random
import sys
from pathlib import Path

import cv2

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "webots" / "lib"))
sys.path.insert(0, str(REPO_ROOT / "ai"))

from datagen.yolo_dataset import CLASS_NAMES  # noqa: E402
from sim_config import load_config  # noqa: E402

log = logging.getLogger("visualize_labels")

# BGR colours per class: ok = green, defects = warm colours
COLORS = {"ok": (60, 180, 60), "scratch": (40, 40, 220),
          "color": (0, 140, 255), "missing_pin": (200, 60, 200)}


def draw(image_path: Path, label_path: Path, out_path: Path) -> None:
    image = cv2.imread(str(image_path))
    height, width = image.shape[:2]
    for line in label_path.read_text(encoding="utf-8").splitlines():
        if not line.strip():
            continue
        cls, cx, cy, w, h = line.split()
        name = CLASS_NAMES[int(cls)]
        cx, cy, w, h = float(cx) * width, float(cy) * height, float(w) * width, float(h) * height
        p0 = (int(cx - w / 2), int(cy - h / 2))
        p1 = (int(cx + w / 2), int(cy + h / 2))
        cv2.rectangle(image, p0, p1, COLORS[name], 2)
        cv2.putText(image, name, (p0[0], max(12, p0[1] - 4)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, COLORS[name], 1, cv2.LINE_AA)
    cv2.imwrite(str(out_path), image)


def main() -> None:
    logging.basicConfig(level=logging.INFO, format="%(levelname)s: %(message)s")
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--count", type=int, default=12)
    parser.add_argument("--split", default="train")
    args = parser.parse_args()

    root = REPO_ROOT / load_config()["dataset"]["output_dir"]
    images = sorted((root / "images" / args.split).glob("*.jpg"))
    if not images:
        log.error("No images in %s", root / "images" / args.split)
        return
    out_dir = root / "preview"
    out_dir.mkdir(exist_ok=True)
    for image in random.sample(images, min(args.count, len(images))):
        draw(image, root / "labels" / args.split / f"{image.stem}.txt", out_dir / image.name)
    log.info("Wrote previews to %s", out_dir)


if __name__ == "__main__":
    main()
