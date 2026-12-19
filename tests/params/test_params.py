"""Tests for config/params v0 (G2). Each test targets a likely mistake."""
import copy
import json
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "tools" / "params"))
import proteus_params as pp  # noqa: E402

FILES = sorted(pp.PARAMS_DIR.glob("*.json"))


@pytest.mark.parametrize("path", FILES, ids=lambda p: p.name)
def test_every_file_passes_schema(path):
    pp.validate(json.loads(path.read_text()), path.name)


def test_validator_rejects_degrees_and_out_of_range():
    doc = json.loads((pp.PARAMS_DIR / "nominal_g2.json").read_text())
    bad = copy.deepcopy(doc); bad["yaw"]["J_eff"]["unit"] = "deg"
    with pytest.raises(pp.ParamError, match="non-SI"):
        pp.validate(bad)
    bad = copy.deepcopy(doc); bad["yaw"]["J_eff"]["value"] = 5.0
    with pytest.raises(pp.ParamError, match="outside range"):
        pp.validate(bad)
    bad = copy.deepcopy(doc); bad["yaw"]["J_eff"]["provenance"] = "guess"
    with pytest.raises(pp.ParamError, match="provenance"):
        pp.validate(bad)


def test_roles_cannot_be_swapped():
    """load_nominal must never silently return truth (and vice versa)."""
    with pytest.raises(pp.ParamError, match="role"):
        pp._load("plant_truth_g2", "nominal")
    with pytest.raises(pp.ParamError, match="role"):
        pp._load("nominal_g2", "plant_truth")


def test_signed_geometry_sr_plt_02_analytic():
    """Positive port thrust -> nose to starboard (+yaw); both thrusters -> +surge."""
    l = pp.load_nominal()["geometry.half_width"]
    B = pp.g2_effectiveness(l)
    assert B[0] == [1.0, 1.0]
    assert B[1][0] > 0 and B[1][1] < 0
    # Equal commands (common mode, the dither direction) give zero yaw.
    assert B[1][0] * 3.0 + B[1][1] * 3.0 == pytest.approx(0.0)


def test_calculated_gains_match_their_formulas():
    """Catches editing J_eff, D1 or omega_n without recomputing gains."""
    n = pp.load_nominal()
    J, D1 = n["yaw.J_eff"], n["yaw.D1"]
    w, z, ri = n["controller.omega_n"], n["controller.zeta"], n["controller.integral_ratio"]
    assert n["controller.Kp"] == pytest.approx(J * w**2, rel=1e-6)
    assert n["controller.Kd"] == pytest.approx(2 * z * w * J - D1, rel=1e-6)
    assert n["controller.Ki"] == pytest.approx(n["controller.Kp"] * ri * w, rel=1e-6)
    assert n["controller.Kd"] > 0


def test_timing_and_bandwidth_consistency():
    n = pp.load_nominal()
    ratio = n["timing.f_ctrl"] / n["timing.f_diag"]
    assert ratio == int(ratio), "decimation must be exact (EXP-000 bug: 50/20 Hz)"
    assert n["timing.diag_window"] * n["timing.f_diag"] == 40  # A-07
    assert n["dither.frequency"] * n["timing.diag_window"] == pytest.approx(1.0)
    assert n["controller.omega_n"] < 1.0 / n["thruster.tau_lag"]
    s = pp.load_sim()
    assert s["simulation.dt"] <= 1.0 / n["timing.f_ctrl"]


def test_v0_carries_exp000_values_unchanged():
    """v0 is a transcription of EXP-000; catch typos in the copy."""
    exp = json.loads((ROOT / "experiments/EXP-000-geometry-feasibility/params_exp000.json").read_text())
    t, n = pp.load_truth(), pp.load_nominal()
    pairs = {
        "geometry.half_width": exp["geometry"]["G12_half_width"],
        "thruster.f_max_fwd": exp["thruster"]["f_max_fwd"],
        "thruster.f_max_rev": exp["thruster"]["f_max_rev"],
        "thruster.tau_lag": exp["thruster"]["tau_lag"],
        "yaw.J_eff": exp["rigid_body"]["J_eff"],
        "yaw.D1": exp["rigid_body"]["D1"],
        "yaw.D2": exp["rigid_body"]["D2"],
    }
    for key, leaf in pairs.items():
        assert t[key] == leaf["value"] == n[key], key
    assert t["surge.X_uu"] == exp["rigid_body"]["Xuu"]["value"]
    assert t["sensors.cam_hfov"] == pytest.approx(80 * 3.141592653589793 / 180, abs=1e-6)


def test_online_code_does_not_reference_truth():
    """Causality guard: no online folder may mention the truth file or loader."""
    online = [ROOT / d for d in ("firmware", "ml")] + [ROOT / "simulation" / "online"]
    hits = []
    for d in online:
        if d.exists():
            for f in d.rglob("*"):
                if f.is_file() and f.suffix in {".py", ".c", ".h", ".m"}:
                    txt = f.read_text(errors="ignore")
                    if "plant_truth" in txt or "load_truth" in txt:
                        hits.append(str(f))
    assert hits == []
