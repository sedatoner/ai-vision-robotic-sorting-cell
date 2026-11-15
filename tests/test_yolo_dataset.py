"""Tests for YOLO label helpers and dataset validation."""

import random

import pytest

from datagen.yolo_dataset import (CLASS_NAMES, assign_split, box_inside, class_id,
                                  data_yaml_text, is_nok, label_line, plan_layout, to_yolo)
from package_dataset import dataset_stats, validate_label_file


def test_class_mapping():
    assert class_id(None) == 0
    assert [class_id(d) for d in ("scratch", "color", "missing_pin")] == [1, 2, 3]
    assert not is_nok(0) and all(is_nok(i) for i in (1, 2, 3))


def test_to_yolo_normalises_and_clips():
    assert to_yolo((100, 100, 200, 300), 400, 400) == pytest.approx((0.375, 0.5, 0.25, 0.5))
    cx, cy, w, h = to_yolo((-50, 0, 50, 100), 200, 100)
    assert (cx, w) == pytest.approx((0.125, 0.25))


def test_box_inside_with_margin():
    assert box_inside((5, 5, 95, 95), 100, 100, margin=4)
    assert not box_inside((2, 5, 95, 95), 100, 100, margin=4)


def test_label_line_format():
    assert label_line(2, (0.5, 0.25, 0.1, 0.2)) == "2 0.500000 0.250000 0.100000 0.200000"


def test_assign_split_ratios():
    rng = random.Random(0)
    draws = [assign_split(rng, {"train": 0.7, "val": 0.2, "test": 0.1}) for _ in range(5000)]
    assert draws.count("train") / 5000 == pytest.approx(0.7, abs=0.03)
    assert draws.count("test") / 5000 == pytest.approx(0.1, abs=0.02)


def test_plan_layout_respects_distance_and_fit():
    rng = random.Random(1)
    poses = plan_layout(rng, 2, (-0.1, 0.1), (-0.1, 0.1), 0.12, lambda x, y, yaw: x > -0.05)
    assert len(poses) == 2
    (x0, y0, _), (x1, y1, _) = poses
    assert ((x0 - x1) ** 2 + (y0 - y1) ** 2) ** 0.5 >= 0.12
    assert all(x > -0.05 for x, _, _ in poses)


def test_plan_layout_gives_up_when_impossible():
    # only one product fits in a 1 cm square when 0.5 m spacing is required
    assert len(plan_layout(random.Random(2), 3, (0, 0.01), (0, 0.01), 0.5, lambda *a: True)) == 1


def test_data_yaml_lists_all_classes():
    text = data_yaml_text()
    assert all(f"{i}: {n}" in text for i, n in enumerate(CLASS_NAMES))


def test_validate_label_file(tmp_path):
    good = tmp_path / "good.txt"
    good.write_text("0 0.5 0.5 0.2 0.2\n3 0.1 0.1 0.05 0.05\n")
    bad = tmp_path / "bad.txt"
    bad.write_text("7 0.5 0.5 0.2 0.2\n1 1.5 0.5 0.2 0.2\n1 0.5 0.5\n")
    assert validate_label_file(good) == []
    assert len(validate_label_file(bad)) == 3


def test_dataset_stats(tmp_path):
    for split in ("train", "val", "test"):
        (tmp_path / "images" / split).mkdir(parents=True)
        (tmp_path / "labels" / split).mkdir(parents=True)
    (tmp_path / "images/train/a.jpg").write_bytes(b"")
    (tmp_path / "labels/train/a.txt").write_text("0 0.5 0.5 0.2 0.2\n2 0.2 0.2 0.1 0.1\n")
    (tmp_path / "images/train/b.jpg").write_bytes(b"")
    (tmp_path / "labels/train/b.txt").write_text("")
    (tmp_path / "images/val/c.jpg").write_bytes(b"")
    stats, errors = dataset_stats(tmp_path)
    assert stats["train"] == {"images": 2, "empty": 1, "ok": 1, "scratch": 0,
                              "color": 1, "missing_pin": 0}
    assert errors == ["missing label for val/c.jpg"]
