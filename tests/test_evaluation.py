"""Tests for threshold-based detection matching."""

import pytest

from evaluation import Detection, confusion_matrix, iou, match, ok_nok_summary

BG = 4


def test_iou():
    assert iou((0, 0, 10, 10), (0, 0, 10, 10)) == 1.0
    assert iou((0, 0, 10, 10), (5, 0, 15, 10)) == pytest.approx(1 / 3)
    assert iou((0, 0, 1, 1), (2, 2, 3, 3)) == 0.0


def test_match_correct_wrong_class_false_alarm_and_miss():
    truths = [(0, (0, 0, 10, 10)), (2, (20, 20, 30, 30)), (3, (50, 50, 60, 60))]
    preds = [Detection(0, 0.9, (0, 0, 10, 10)),        # correct
             Detection(0, 0.8, (20, 20, 30, 30)),      # color predicted as ok
             Detection(1, 0.7, (80, 80, 90, 90))]      # false alarm
    pairs = match(preds, truths, num_classes=4)
    assert sorted(pairs) == sorted([(0, 0), (0, 2), (1, BG), (BG, 3)])


def test_duplicate_box_counts_as_false_alarm():
    truths = [(1, (0, 0, 10, 10))]
    preds = [Detection(1, 0.9, (0, 0, 10, 10)), Detection(1, 0.6, (0, 0, 10, 9))]
    assert sorted(match(preds, truths, 4)) == [(1, 1), (1, BG)]


def test_ok_nok_summary():
    pairs = [(0, 0), (0, 2), (1, BG), (BG, 3), (2, 1), (1, 0)]
    s = ok_nok_summary(confusion_matrix(pairs, 4))
    assert s["nok_total"] == 3 and s["nok_rejected"] == 1
    assert s["nok_passed_as_ok"] == 1 and s["nok_not_detected"] == 1
    assert s["ok_total"] == 2 and s["ok_false_reject"] == 1
    assert s["false_alarms"] == 1


def test_ok_rule_rejects_unsure_ok_only():
    from evaluation import apply_ok_rule
    preds = [Detection(0, 0.97, (0, 0, 1, 1)), Detection(0, 0.6, (0, 0, 1, 1)),
             Detection(2, 0.4, (0, 0, 1, 1))]
    assert [d.cls for d in apply_ok_rule(preds, 0.9)] == [0, 1, 2]
