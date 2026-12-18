"""Dynamic-model and estimator checks that catch the likely mistakes."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from allocation import YawLUT  # noqa: E402
from dynamics import Arm, metrics, simulate  # noqa: E402
from geometry import build_geometries, load_params  # noqa: E402
from observability import healthy_predictor  # noqa: E402
from sensing import Estimator  # noqa: E402

P = load_params()
G = build_geometries(P)


@pytest.fixture(scope="module")
def g1():
    g = G["G1"]
    return g, YawLUT(g, np.ones(2), P["L_ref"], P["w_constraint"], 35.0)


def test_positive_moment_turns_nose_to_starboard(g1):
    g, lut = g1
    # healthy, no control action needed: hold 0 with a POSITIVE external moment only
    log = simulate(g, P, np.ones(2), 1e9, +2.0, lut, Arm("PD", ki_on=False), t_end=1.0)
    assert log["psi"][20] > 0       # load pushes nose to starboard before feedback catches it


def test_step_halving_changes_metrics_little(g1):
    # SR-PLT-05 analogue: halve the integration step, metrics must agree within 2 %
    g, lut = g1
    a = np.array([0.6, 1.0])
    m1 = metrics(simulate(g, P, a, 15.0, -3.5, lut, Arm("NOM-PID"), dt=0.005), 15.0)
    m2 = metrics(simulate(g, P, a, 15.0, -3.5, lut, Arm("NOM-PID"), dt=0.0025), 15.0)
    for k in ("rmse_deg", "peak_reversal_deg", "X_rms"):
        assert m2[k] == pytest.approx(m1[k], rel=0.02)


def test_fault_aware_equals_nominal_when_no_loss(g1):
    g, lut = g1
    lut_fa = YawLUT(g, np.ones(2), P["L_ref"], P["w_constraint"], 35.0)
    a = np.ones(2)
    m_nom = metrics(simulate(g, P, a, 15.0, -3.5, lut, Arm("NOM-PID")), 15.0)
    m_fa = metrics(simulate(g, P, a, 15.0, -3.5, lut, Arm("FA", switch_to=lut_fa, switch_time=17.0)), 15.0)
    assert m_fa == pytest.approx(m_nom)


def test_predictor_is_causal(g1):
    # SR-DIA-02 analogue: changing FUTURE issued commands must not change past predictions
    g, lut = g1
    log = simulate(g, P, np.ones(2), 1e9, 0.0, lut, Arm("NOM-PID"), t_end=20.0)
    r1 = healthy_predictor(log, g, P)
    k = 1000
    log2 = {key: (v.copy() if isinstance(v, np.ndarray) else v) for key, v in log.items()}
    # differential change (+port, -stbd) creates yaw; a common-mode change would be in the
    # yaw null space and correctly leave r_pred unchanged.
    log2["f_cmd"][k:] += np.array([5.0, -5.0])
    r2 = healthy_predictor(log2, g, P)
    assert np.array_equal(r1[: k + 1], r2[: k + 1])
    assert not np.allclose(r1[k + 2:], r2[k + 2:])


def test_predictor_does_not_see_hidden_loss(g1):
    # changing the hidden effectiveness with the SAME issued commands must not change r_pred
    g, lut = g1
    log = simulate(g, P, np.ones(2), 1e9, 0.0, lut, Arm("NOM-PID"), t_end=20.0)
    r1 = healthy_predictor(log, g, P)
    log["N_act"] = log["N_act"] * 0.5          # hidden truth altered, observable commands unchanged
    assert np.array_equal(r1, healthy_predictor(log, g, P))


def test_outage_never_produces_visual_update(g1):
    # SR-DIA-04 analogue: an invalid camera must not be consumed as a measurement (no silent zero rate)
    g, lut = g1
    est = Estimator(P, "S2", 0.0, outage=(5.0, 15.0), seed=3)
    simulate(g, P, np.ones(2), 1e9, 0.0, lut, Arm("NOM-PID"), t_end=20.0, heading_source=est)
    t = np.array(est.log["t"])
    valid = np.array(est.log["vis_valid"])
    delay = P["cam_delay"]
    assert not valid[(t >= 5.0 + delay + 0.02) & (t < 15.0 + delay - 0.02)].any()
    assert valid[t > 16.0].any()


def test_bumpless_transfer_reduces_switch_transient():
    # Without re-initialising the integrator, restoring full moment at the allocator switch
    # over-drives the vehicle. With bumpless transfer the post-switch excursion must be smaller.
    g = G["G3"]
    lut = YawLUT(g, np.ones(4), P["L_ref"], P["w_constraint"], 75.0)
    a = np.array([0.5, 1.0, 1.0, 1.0])
    lut_fa = YawLUT(g, a, P["L_ref"], P["w_constraint"], 75.0)
    peaks = {}
    for bl in (False, True):
        log = simulate(g, P, a, 15.0, -14.85, lut, Arm("FA", switch_to=lut_fa, switch_time=17.0,
                                                          bumpless=bl, a_hat=a), t_end=24.0)
        m = (log["t"] > 17.0) & (log["t"] < 24.0)
        peaks[bl] = np.max(np.abs(np.rad2deg(log["psi_ref"][m] - log["psi"][m])))
    assert peaks[True] < 0.5 * peaks[False]
