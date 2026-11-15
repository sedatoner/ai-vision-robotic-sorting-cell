"""Detection matching and confusion matrix at a fixed confidence threshold.

Ultralytics' validation sweeps all confidence thresholds (good for mAP), but
the cell runs with ONE threshold. This module answers the practical question:
at the threshold we will deploy, what does the model get wrong?

Boxes are pixel ``(x0, y0, x1, y1)``. Matching is class-agnostic and greedy by
confidence: each prediction takes the unmatched ground-truth box with the
highest IoU >= ``iou_threshold``. Then

* matched pair          -> cell [predicted class, true class]
* unmatched prediction  -> cell [predicted class, background]  (false alarm)
* unmatched ground truth -> cell [background, true class]      (missed part)

Matrix layout matches Ultralytics: rows = predicted, columns = true,
last index = background.
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence

import numpy as np

Box = Sequence[float]


@dataclass(frozen=True)
class Detection:
    cls: int
    conf: float
    box: Box


def iou(a: Box, b: Box) -> float:
    ix = max(0.0, min(a[2], b[2]) - max(a[0], b[0]))
    iy = max(0.0, min(a[3], b[3]) - max(a[1], b[1]))
    inter = ix * iy
    union = (a[2] - a[0]) * (a[3] - a[1]) + (b[2] - b[0]) * (b[3] - b[1]) - inter
    return inter / union if union > 0 else 0.0


def match(predictions: Sequence[Detection], truths: Sequence[tuple[int, Box]],
          num_classes: int, iou_threshold: float = 0.5) -> list[tuple[int, int]]:
    """Return (predicted, true) class pairs; ``num_classes`` = background."""
    background = num_classes
    used: set[int] = set()
    pairs: list[tuple[int, int]] = []
    for det in sorted(predictions, key=lambda d: d.conf, reverse=True):
        best, best_iou = -1, iou_threshold
        for index, (_, truth_box) in enumerate(truths):
            if index in used:
                continue
            overlap = iou(det.box, truth_box)
            if overlap >= best_iou:
                best, best_iou = index, overlap
        if best >= 0:
            used.add(best)
            pairs.append((det.cls, truths[best][0]))
        else:
            pairs.append((det.cls, background))
    pairs.extend((background, cls) for i, (cls, _) in enumerate(truths) if i not in used)
    return pairs


def apply_ok_rule(predictions: Sequence[Detection], ok_min_conf: float,
                  ok_class: int = 0, reject_class: int = 1) -> list[Detection]:
    """Fail-safe rule: an "ok" detection below ``ok_min_conf`` becomes NOK.

    ``reject_class`` is only a stand-in for "some defect" - use the result for
    the OK/NOK summary, not for the per-class confusion matrix.
    """
    return [Detection(reject_class, d.conf, d.box)
            if d.cls == ok_class and d.conf < ok_min_conf else d for d in predictions]


def confusion_matrix(pairs: Sequence[tuple[int, int]], num_classes: int) -> np.ndarray:
    matrix = np.zeros((num_classes + 1, num_classes + 1), dtype=int)
    for predicted, true in pairs:
        matrix[predicted, true] += 1
    return matrix


def ok_nok_summary(matrix: np.ndarray, ok_class: int = 0) -> dict[str, int]:
    """Collapse the matrix to what matters for sorting (any defect = NOK)."""
    n = matrix.shape[0] - 1
    nok = [c for c in range(n) if c != ok_class]
    bg = n
    return {
        "nok_total": int(matrix[:, nok].sum()),
        "nok_rejected": int(matrix[np.ix_(nok, nok)].sum()),
        "nok_passed_as_ok": int(matrix[ok_class, nok].sum()),
        "nok_not_detected": int(matrix[bg, nok].sum()),
        "ok_total": int(matrix[:, ok_class].sum()),
        "ok_false_reject": int(matrix[nok, ok_class].sum()),
        "ok_not_detected": int(matrix[bg, ok_class].sum()),
        "false_alarms": int(matrix[:n, bg].sum()),
    }
