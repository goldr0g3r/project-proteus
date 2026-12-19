"""Analytic tests of the Python reference G2 plant (SR-PLT-01/02/05).

Expected values are computed here from the equations, not read from the
reference traces, so a wrong plant cannot agree with itself.
"""
import copy
import csv
import hashlib
import json
import math
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "simulation" / "python_ref"))
import g2_plant  # noqa: E402

SCEN = json.loads((ROOT / "tests/plant/scenarios_g2.json").read_text())["scenarios"]
P = g2_plant.plant_from_truth()
DT = g2_plant.pp.load_sim("g2")["simulation.dt"]


def run(name, p=P, dt=DT):
    return g2_plant.simulate(SCEN[name], p, dt)


def quad_root(c2, c1, c0):
    """Positive root of c2 x^2 + c1 x - c0 = 0 (steady state with quadratic damping)."""
    return (-c1 + math.sqrt(c1 * c1 + 4 * c2 * c0)) / (2 * c2)


def steady_r(moment, p=P):
    s = math.copysign(1.0, moment)
    return s * quad_root(p["D2"], p["D1"], abs(moment))


def steady_u(force, p=P):
    s = math.copysign(1.0, force)
    return s * quad_root(p["Xuu"], p["Xu"], abs(force))


def test_sr_plt_02_single_thruster_signs():
    """Port alone: nose to starboard (+r); starboard alone: -r. Both push forward."""
    port, stbd = run("port_step")[-1], run("stbd_step")[-1]
    assert port["r"] > 0 and stbd["r"] < 0
    assert port["u"] > 0 and stbd["u"] > 0


def test_common_mode_gives_no_yaw():
    rows = run("common_mode")
    assert max(abs(r["r"]) for r in rows) < 1e-12
    assert rows[-1]["u"] == pytest.approx(steady_u(20.0), rel=1e-3)


def test_steady_yaw_rate_matches_quadratic_damping():
    """M = l*(10 - (-10)) = 4 N*m; 0 = M - D1 r - D2 r^2."""
    assert run("differential")[-1]["r"] == pytest.approx(steady_r(P["l"] * 20.0), rel=1e-3)


def test_effectiveness_scales_lagged_force_not_command():
    """a_port = 0.5: lagged state f stays 10 N, effective force is 5 N."""
    end = run("port_loss_50")[-1]
    assert end["f_port"] == pytest.approx(10.0, rel=1e-3)
    assert end["fe_port"] == pytest.approx(5.0, rel=1e-3)
    assert end["r"] == pytest.approx(steady_r(P["l"] * (5.0 + 10.0)), rel=1e-3)
    assert end["u"] == pytest.approx(steady_u(5.0 - 10.0), rel=1e-3)


def test_external_moment_sign_and_size():
    assert run("external_load")[-1]["r"] == pytest.approx(steady_r(2.0), rel=1e-3)


def test_command_saturation_limits():
    end = run("saturation")[-1]
    assert end["f_port"] == pytest.approx(P["f_fwd"], rel=1e-6)
    assert end["f_stbd"] == pytest.approx(-P["f_rev"], rel=1e-6)


def test_first_order_lag_reaches_63_percent_at_T():
    rows = run("port_step")
    k = round((0.5 + P["T"]) / DT)
    assert rows[k]["f_port"] == pytest.approx(10.0 * (1 - math.exp(-1)), rel=1e-3)


def test_ned_kinematics_while_turning():
    """n and e equal the integral of u*cos(psi), u*sin(psi) (trapezoid on logged samples)."""
    rows = run("turn_and_surge")
    n = e = 0.0
    for a, b in zip(rows, rows[1:]):
        n += 0.5 * DT * (a["u"] * math.cos(a["psi"]) + b["u"] * math.cos(b["psi"]))
        e += 0.5 * DT * (a["u"] * math.sin(a["psi"]) + b["u"] * math.sin(b["psi"]))
    assert rows[-1]["n"] == pytest.approx(n, abs=1e-3)
    assert rows[-1]["e"] == pytest.approx(e, abs=1e-3)


def test_sr_plt_05_step_halving():
    """Halving dt changes the turn_and_surge trace by < 1e-6 rad / m (RK4 at 5 ms)."""
    a, b = run("turn_and_surge"), run("turn_and_surge", dt=DT / 2)
    worst = max(abs(ra[k] - rb[k]) for ra, rb in zip(a, b[::2]) for k in ("psi", "n", "e"))
    assert worst < 1e-6


def test_sign_mutation_is_caught():
    """A plant with port/starboard arms swapped must fail the sign test."""
    bad = copy.deepcopy(P); bad["l"] = -P["l"]
    assert run("port_step", p=bad)[-1]["r"] < 0


def test_reference_traces_are_current():
    """CSVs must match what the generator would write now (catches stale traces)."""
    man = json.loads((ROOT / "tests/plant/reference/manifest.json").read_text())
    for fname, digest in man["params_sha256"].items():
        assert hashlib.sha256((ROOT / "config/params" / fname).read_bytes()).hexdigest() == digest, fname
    rows = list(csv.DictReader((ROOT / "tests/plant/reference/turn_and_surge.csv").open()))
    fresh = run("turn_and_surge")
    assert float(rows[-1]["psi"]) == pytest.approx(fresh[-1]["psi"], abs=1e-9)
