"""Evaluate the trained model locally (CPU) at the deployment threshold.

Usage (from the repository root)::

    python ai/evaluate_model.py                 # test split, conf from config.yaml
    python ai/evaluate_model.py --conf 0.25     # try another threshold

Prints the confusion matrix and OK/NOK summary, measures CPU inference time
and saves every wrong image (with predicted boxes) to ``ai/results/errors/``.
Results are also written to ``ai/results/local_eval.json``.
"""

from __future__ import annotations

import argparse
import json
import logging
import shutil
import sys
import time
from pathlib import Path

REPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(REPO_ROOT / "webots" / "lib"))
sys.path.insert(0, str(REPO_ROOT / "ai"))

from datagen.yolo_dataset import CLASS_NAMES  # noqa: E402
from evaluation import (Detection, apply_ok_rule, confusion_matrix, match,  # noqa: E402
                        ok_nok_summary)  # noqa: E402
from sim_config import load_config  # noqa: E402

log = logging.getLogger("evaluate_model")


def read_truth(label_path: Path, width: int, height: int) -> list[tuple[int, list[float]]]:
    truths = []
    for line in label_path.read_text(encoding="utf-8").splitlines():
        if line.strip():
            cls, cx, cy, w, h = (float(v) for v in line.split())
            truths.append((int(cls), [(cx - w / 2) * width, (cy - h / 2) * height,
                                      (cx + w / 2) * width, (cy + h / 2) * height]))
    return truths


def main() -> None:
    from ultralytics import YOLO

    logging.basicConfig(level=logging.INFO, format="%(levelname)s: %(message)s")
    cfg = load_config()
    vision = cfg["vision"]
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--conf", type=float, default=vision["confidence_threshold"])
    parser.add_argument("--split", default="test")
    args = parser.parse_args()

    model = YOLO(str(REPO_ROOT / vision["model_path"]))
    root = REPO_ROOT / cfg["dataset"]["output_dir"]
    images = sorted((root / "images" / args.split).glob("*.jpg"))
    error_dir = REPO_ROOT / "ai" / "results" / "errors"
    shutil.rmtree(error_dir, ignore_errors=True)
    error_dir.mkdir(parents=True)

    nc = len(CLASS_NAMES)
    ok_min = vision["ok_min_confidence"]
    all_pairs: list[tuple[int, int]] = []
    rule_pairs: list[tuple[int, int]] = []
    errors: list[dict] = []
    times_ms: list[float] = []
    for image in images:
        start = time.perf_counter()
        result = model.predict(str(image), conf=args.conf, iou=vision["nms_iou"],
                               device="cpu", verbose=False)[0]
        times_ms.append((time.perf_counter() - start) * 1000)
        height, width = result.orig_shape
        preds = [Detection(int(c), float(p), b.tolist()) for c, p, b in
                 zip(result.boxes.cls, result.boxes.conf, result.boxes.xyxy)]
        truths = read_truth(root / "labels" / args.split / f"{image.stem}.txt", width, height)
        pairs = match(preds, truths, nc)
        all_pairs.extend(pairs)
        rule_pairs.extend(match(apply_ok_rule(preds, ok_min), truths, nc))
        wrong = [(p, t) for p, t in pairs if p != t]
        if wrong:
            names = [*CLASS_NAMES, "background"]
            errors.append({"image": image.name,
                           "wrong": [f"true {names[t]} -> predicted {names[p]}" for p, t in wrong],
                           "confidences": [round(d.conf, 3) for d in preds]})
            result.save(filename=str(error_dir / image.name))

    matrix = confusion_matrix(all_pairs, nc)
    summary = ok_nok_summary(matrix)
    rule_summary = ok_nok_summary(confusion_matrix(rule_pairs, nc))
    warm = times_ms[3:] or times_ms           # first calls include model warm-up
    report = {"split": args.split, "images": len(images), "conf": args.conf,
              "labels": [*CLASS_NAMES, "background"],
              "confusion_rows_predicted_cols_true": matrix.tolist(),
              "ok_nok": summary, "ok_min_confidence": ok_min,
              "ok_nok_with_failsafe_rule": rule_summary, "errors": errors,
              "cpu_ms_per_image": {"mean": round(sum(warm) / len(warm), 1),
                                   "max": round(max(warm), 1)}}
    out = REPO_ROOT / "ai" / "results" / "local_eval.json"
    out.write_text(json.dumps(report, indent=2), encoding="utf-8")

    labels = [*CLASS_NAMES, "bg"]
    print(f"\nConfusion matrix @ conf {args.conf} (rows = predicted, cols = true)")
    print(" " * 12 + "".join(f"{n:>12}" for n in labels))
    for name, row in zip(labels, matrix):
        print(f"{name:>12}" + "".join(f"{v:>12}" for v in row))
    print("\nOK/NOK:", json.dumps(summary))
    print(f"OK/NOK with fail-safe rule (ok needs conf >= {ok_min}):", json.dumps(rule_summary))
    print("CPU ms/image:", report["cpu_ms_per_image"])
    for entry in errors:
        print(entry["image"], entry["wrong"], entry["confidences"])
    log.info("Wrote %s and %d error image(s) to %s", out, len(errors), error_dir)


if __name__ == "__main__":
    main()
