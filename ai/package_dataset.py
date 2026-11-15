"""Validate the generated YOLO dataset, print statistics and zip it for Colab.

Usage (from the repository root)::

    python ai/package_dataset.py            # uses dataset.output_dir from config.yaml
    python ai/package_dataset.py --no-zip   # only check + statistics
"""

from __future__ import annotations

import argparse
import logging
import sys
import zipfile
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "webots" / "lib"))
sys.path.insert(0, str(REPO_ROOT / "ai"))

from datagen.yolo_dataset import CLASS_NAMES, SPLITS  # noqa: E402

log = logging.getLogger("package_dataset")


def validate_label_file(path: Path) -> list[str]:
    """Return a list of problems in one YOLO label file (empty = valid)."""
    errors = []
    for number, line in enumerate(path.read_text(encoding="utf-8").splitlines(), 1):
        parts = line.split()
        if not parts:
            continue
        if len(parts) != 5:
            errors.append(f"{path.name}:{number}: expected 5 values, got {len(parts)}")
            continue
        try:
            cls = int(parts[0])
            values = [float(p) for p in parts[1:]]
        except ValueError:
            errors.append(f"{path.name}:{number}: not a number")
            continue
        if not 0 <= cls < len(CLASS_NAMES):
            errors.append(f"{path.name}:{number}: unknown class {cls}")
        if any(not 0.0 <= v <= 1.0 for v in values) or values[2] <= 0 or values[3] <= 0:
            errors.append(f"{path.name}:{number}: box out of range {values}")
    return errors


def dataset_stats(root: Path) -> tuple[dict[str, dict[str, int]], list[str]]:
    """Per split: image count, empty images and objects per class; plus errors."""
    stats: dict[str, dict[str, int]] = {}
    errors: list[str] = []
    for split in SPLITS:
        images = sorted((root / "images" / split).glob("*.jpg"))
        entry = {"images": len(images), "empty": 0, **{n: 0 for n in CLASS_NAMES}}
        for image in images:
            label = root / "labels" / split / f"{image.stem}.txt"
            if not label.exists():
                errors.append(f"missing label for {split}/{image.name}")
                continue
            errors.extend(validate_label_file(label))
            lines = [ln for ln in label.read_text(encoding="utf-8").splitlines() if ln.strip()]
            if not lines:
                entry["empty"] += 1
            for line in lines:
                cls = int(line.split()[0])
                if 0 <= cls < len(CLASS_NAMES):
                    entry[CLASS_NAMES[cls]] += 1
        stats[split] = entry
    return stats, errors


def make_zip(root: Path, zip_path: Path) -> int:
    """Zip images/, labels/ and data.yaml (JPEGs are stored, not recompressed)."""
    files = [root / "data.yaml", *sorted((root / "images").rglob("*.jpg")),
             *sorted((root / "labels").rglob("*.txt"))]
    with zipfile.ZipFile(zip_path, "w") as archive:
        for file in files:
            method = zipfile.ZIP_STORED if file.suffix == ".jpg" else zipfile.ZIP_DEFLATED
            archive.write(file, file.relative_to(root).as_posix(), compress_type=method)
    return len(files)


def main() -> int:
    from sim_config import load_config  # config loader shared with Webots

    logging.basicConfig(level=logging.INFO, format="%(levelname)s: %(message)s")
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--no-zip", action="store_true", help="only validate")
    args = parser.parse_args()

    root = REPO_ROOT / load_config()["dataset"]["output_dir"]
    if not (root / "data.yaml").exists():
        log.error("%s/data.yaml not found - run the dataset_gen.wbt world first", root)
        return 1

    stats, errors = dataset_stats(root)
    header = f"{'split':<6}{'images':>8}{'empty':>7}" + "".join(f"{n:>13}" for n in CLASS_NAMES)
    print(header)
    for split, entry in stats.items():
        print(f"{split:<6}{entry['images']:>8}{entry['empty']:>7}"
              + "".join(f"{entry[n]:>13}" for n in CLASS_NAMES))
    for error in errors[:20]:
        log.error(error)
    if errors:
        log.error("%d problem(s) found - not zipping", len(errors))
        return 1

    if not args.no_zip:
        zip_path = root.parent / f"{root.name}.zip"
        count = make_zip(root, zip_path)
        log.info("Wrote %s (%d files, %.1f MB) - upload this to Colab",
                 zip_path, count, zip_path.stat().st_size / 1e6)
    return 0


if __name__ == "__main__":
    sys.exit(main())
