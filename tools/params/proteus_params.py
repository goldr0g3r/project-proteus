"""Load and validate PROTEUS parameter files (config/params/*.json).

One parameter source (AGENTS.md section 3): every leaf is
{"value", "unit", "provenance", "source", "range"} in SI units.

Truth vs nominal:
- plant_truth_<geom>.json: what the simulated vehicle really is. Only the
  plant and the offline evaluator may call load_truth().
- nominal_<geom>.json: what online code (controller, allocator, A2,
  predictor, estimators, B5) believes. Online code calls load_nominal() only.
"""
from __future__ import annotations

import json
from pathlib import Path

PARAMS_DIR = Path(__file__).resolve().parents[2] / "config" / "params"
PROVENANCE = {"measured", "manufacturer", "calculated", "assumed", "estimated"}
LEAF_KEYS = {"value", "unit", "provenance", "source", "range"}
NON_SI_UNITS = {"deg", "deg/s", "rpm", "mm", "cm", "g", "ms", "kgf", "lbf"}


class ParamError(ValueError):
    """A parameter file breaks the schema or its declared role."""


def _leaves(node: dict, prefix: str = ""):
    for key, val in node.items():
        if key.startswith("_"):
            continue
        path = f"{prefix}{key}"
        if isinstance(val, dict) and "value" in val:
            yield path, val
        elif isinstance(val, dict):
            yield from _leaves(val, path + ".")
        else:
            raise ParamError(f"{path}: expected a parameter object or a group")


def validate(doc: dict, name: str = "<doc>") -> None:
    """Raise ParamError if any leaf breaks the schema, unit or range rules."""
    if "_meta" not in doc or "role" not in doc["_meta"]:
        raise ParamError(f"{name}: missing _meta.role")
    for path, leaf in _leaves(doc):
        where = f"{name}:{path}"
        if set(leaf) != LEAF_KEYS:
            raise ParamError(f"{where}: keys {sorted(leaf)} != {sorted(LEAF_KEYS)}")
        if leaf["provenance"] not in PROVENANCE:
            raise ParamError(f"{where}: provenance {leaf['provenance']!r}")
        if leaf["unit"] in NON_SI_UNITS:
            raise ParamError(f"{where}: non-SI unit {leaf['unit']!r}")
        if not str(leaf["source"]).strip():
            raise ParamError(f"{where}: empty source")
        lo, hi = leaf["range"]
        if not lo <= hi:
            raise ParamError(f"{where}: range {leaf['range']} is reversed")
        if not lo <= leaf["value"] <= hi:
            raise ParamError(f"{where}: value {leaf['value']} outside range {leaf['range']}")


def _load(stem: str, role: str) -> dict:
    path = PARAMS_DIR / f"{stem}.json"
    doc = json.loads(path.read_text(encoding="utf-8"))
    validate(doc, path.name)
    if doc["_meta"]["role"] != role:
        raise ParamError(f"{path.name}: role {doc['_meta']['role']!r}, expected {role!r}")
    return doc


def values(doc: dict) -> dict[str, float]:
    """Flatten to {"yaw.J_eff": 0.35, ...} (values only, SI)."""
    return {path: leaf["value"] for path, leaf in _leaves(doc)}


def load_nominal(geometry: str = "g2") -> dict[str, float]:
    """Parameters online code may use."""
    return values(_load(f"nominal_{geometry}", "nominal"))


def load_truth(geometry: str = "g2") -> dict[str, float]:
    """PLANT TRUTH: simulated plant and offline evaluator only."""
    return values(_load(f"plant_truth_{geometry}", "plant_truth"))


def load_sim(geometry: str = "g2") -> dict[str, float]:
    return values(_load(f"sim_{geometry}", "simulation"))


def g2_effectiveness(half_width: float) -> list[list[float]]:
    """Rows [surge force; yaw moment], columns [port, starboard].

    Thruster i at (x_i, y_i) pushing along (dx, dy) gives surge dx and yaw
    moment x_i*dy - y_i*dx. Port (0, -l), starboard (0, +l), both (1, 0):
    port yaw arm = -(-l)*1 = +l, starboard = -l.
    """
    l = half_width
    return [[1.0, 1.0], [+l, -l]]
