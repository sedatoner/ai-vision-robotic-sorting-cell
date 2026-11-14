"""Random product generation for the conveyor (pure Python, no Webots needed).

A product is a ``PinPlate`` (see webots/protos/PinPlate.proto): a square
plate with four pins. Defect types:

* ``scratch``     - dark line on the top surface
* ``color``       - base colour clearly different from the nominal colour
* ``missing_pin`` - one or two of the four pins are missing

``random_spec`` draws a product description, ``to_proto_string`` turns it
into a VRML string that the supervisor imports into the running world.
The ground-truth defect is stored in the node's ``customData`` so later
stages (dataset generation, evaluation) can read it.
"""

from __future__ import annotations

import math
import random
from dataclasses import dataclass, field
from typing import Any

DEFECT_TYPES: tuple[str, ...] = ("scratch", "color", "missing_pin")
PIN_COUNT = 4


@dataclass(frozen=True)
class ProductSpec:
    """Everything needed to build one product instance."""

    product_id: int
    defect: str | None                      # None = OK product
    base_color: tuple[float, float, float]
    pins: tuple[bool, ...] = (True,) * PIN_COUNT
    scratch_length: float = 0.0             # 0 = no scratch
    scratch_width: float = 0.002
    scratch_offset: tuple[float, float] = (0.0, 0.0)
    scratch_angle: float = 0.0
    extra: dict[str, Any] = field(default_factory=dict)

    @property
    def is_ok(self) -> bool:
        return self.defect is None

    @property
    def node_name(self) -> str:
        return f"product_{self.product_id}"


def _clamp01(value: float) -> float:
    return max(0.0, min(1.0, value))


def _jitter_color(rng: random.Random, color: list[float] | tuple[float, ...],
                  amount: float) -> tuple[float, float, float]:
    r, g, b = (_clamp01(c + rng.uniform(-amount, amount)) for c in color)
    return (r, g, b)


def choose_defect(rng: random.Random, cfg: dict[str, Any]) -> str | None:
    """Return a defect type, or None for an OK product."""
    if rng.random() >= cfg["defect_probability"]:
        return None
    weights = cfg["defect_weights"]
    types = [t for t in DEFECT_TYPES if weights.get(t, 0) > 0]
    return rng.choices(types, weights=[weights[t] for t in types], k=1)[0]


def random_spec(product_id: int, rng: random.Random, cfg: dict[str, Any]) -> ProductSpec:
    """Draw a random product according to the ``products`` config section."""
    defect = choose_defect(rng, cfg)
    base_color = _jitter_color(rng, cfg["nominal_color"], cfg["color_jitter"])
    pins: tuple[bool, ...] = (True,) * PIN_COUNT
    scratch: dict[str, Any] = {}

    if defect == "color":
        base_color = _jitter_color(rng, rng.choice(cfg["defect_colors"]), cfg["color_jitter"])
    elif defect == "missing_pin":
        missing = set(rng.sample(range(PIN_COUNT), k=rng.choice((1, 1, 2))))
        pins = tuple(i not in missing for i in range(PIN_COUNT))
    elif defect == "scratch":
        scratch = {
            "scratch_length": rng.uniform(0.02, 0.05),
            "scratch_width": rng.uniform(0.0015, 0.003),
            "scratch_offset": (rng.uniform(-0.012, 0.012), rng.uniform(-0.012, 0.012)),
            "scratch_angle": rng.uniform(0.0, math.pi),
        }

    return ProductSpec(product_id=product_id, defect=defect,
                       base_color=base_color, pins=pins, **scratch)


def _fmt(value: float) -> str:
    return f"{value:.4f}"


def to_proto_string(spec: ProductSpec, x: float, y: float, z: float, yaw: float) -> str:
    """Build the VRML node string for ``Field.importMFNodeFromString``."""
    pins = " ".join("TRUE" if p else "FALSE" for p in spec.pins)
    color = " ".join(_fmt(c) for c in spec.base_color)
    defect = spec.defect or "none"
    return (
        "PinPlate { "
        f"translation {_fmt(x)} {_fmt(y)} {_fmt(z)} "
        f"rotation 0 0 1 {_fmt(yaw)} "
        f'name "{spec.node_name}" '
        f"baseColor {color} "
        f"pins [ {pins} ] "
        f"scratchLength {_fmt(spec.scratch_length)} "
        f"scratchWidth {_fmt(spec.scratch_width)} "
        f"scratchOffset {_fmt(spec.scratch_offset[0])} {_fmt(spec.scratch_offset[1])} "
        f"scratchAngle {_fmt(spec.scratch_angle)} "
        f'customData "id={spec.product_id};defect={defect}" '
        "}"
    )


def parse_custom_data(text: str) -> dict[str, str]:
    """Parse ``"id=3;defect=scratch"`` back into a dict."""
    result: dict[str, str] = {}
    for part in text.split(";"):
        if "=" in part:
            key, value = part.split("=", 1)
            result[key.strip()] = value.strip()
    return result
