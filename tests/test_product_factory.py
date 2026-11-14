"""Unit tests for the random product generator."""

import random
from collections import Counter

import pytest

from product_factory import (
    DEFECT_TYPES,
    choose_defect,
    parse_custom_data,
    random_spec,
    to_proto_string,
)
from sim_config import load_config


@pytest.fixture()
def cfg() -> dict:
    return dict(load_config()["products"])


def test_defect_ratio_matches_config(cfg):
    rng = random.Random(1)
    n = 5000
    defects = [choose_defect(rng, cfg) for _ in range(n)]
    ratio = sum(d is not None for d in defects) / n
    assert abs(ratio - cfg["defect_probability"]) < 0.03
    assert set(d for d in defects if d) == set(DEFECT_TYPES)


def test_zero_weight_defect_is_never_chosen(cfg):
    cfg["defect_probability"] = 1.0
    cfg["defect_weights"] = {"scratch": 1.0, "color": 0.0, "missing_pin": 1.0}
    rng = random.Random(2)
    counts = Counter(choose_defect(rng, cfg) for _ in range(500))
    assert counts["color"] == 0


@pytest.mark.parametrize("defect", DEFECT_TYPES)
def test_each_defect_is_rendered(cfg, defect):
    cfg["defect_probability"] = 1.0
    cfg["defect_weights"] = {t: (1.0 if t == defect else 0.0) for t in DEFECT_TYPES}
    spec = random_spec(7, random.Random(3), cfg)
    assert spec.defect == defect and not spec.is_ok
    if defect == "missing_pin":
        assert 1 <= spec.pins.count(False) <= 2
    elif defect == "scratch":
        assert spec.scratch_length > 0
    elif defect == "color":
        nominal = cfg["nominal_color"]
        assert max(abs(a - b) for a, b in zip(spec.base_color, nominal)) > 0.1


def test_ok_product_has_no_defect_features(cfg):
    cfg["defect_probability"] = 0.0
    spec = random_spec(1, random.Random(4), cfg)
    assert spec.is_ok
    assert all(spec.pins) and spec.scratch_length == 0
    assert all(0.0 <= c <= 1.0 for c in spec.base_color)


def test_proto_string_contains_ground_truth(cfg):
    cfg["defect_probability"] = 1.0
    cfg["defect_weights"] = {"scratch": 0, "color": 0, "missing_pin": 1}
    spec = random_spec(42, random.Random(5), cfg)
    text = to_proto_string(spec, -1.4, 0.01, 0.752, 0.5)
    assert text.startswith("PinPlate {") and text.endswith("}")
    assert 'name "product_42"' in text
    assert "FALSE" in text
    custom = text.split('customData "')[1].split('"')[0]
    assert parse_custom_data(custom) == {"id": "42", "defect": "missing_pin"}


def test_seed_makes_products_reproducible(cfg):
    a = [random_spec(i, random.Random(9), cfg) for i in range(5)]
    b = [random_spec(i, random.Random(9), cfg) for i in range(5)]
    assert a == b
