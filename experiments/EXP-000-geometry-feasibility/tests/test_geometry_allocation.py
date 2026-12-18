"""Tests that catch the likely mistakes: signs, units, null space, envelopes, LUT."""
import sys
from pathlib import Path

import numpy as np
import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from allocation import YawLUT, allocate, yaw_envelope  # noqa: E402
from geometry import N, X, Y, build_geometries, load_params, null_space, scaled_rows  # noqa: E402

P = load_params()
G = build_geometries(P)
U, L = P["f_max_fwd"], -P["f_max_rev"]
l = P["G12_half_width"]


def test_sign_port_thrust_turns_nose_to_starboard():
    # SR-PLT-02 analogue: +port force, x forward, y starboard, z down -> +N (nose to starboard).
    B = G["G1"].B
    assert B[N, 0] == pytest.approx(+l)
    assert B[N, 1] == pytest.approx(-l)
    assert B[X, 0] == pytest.approx(1.0) and B[Y, 0] == pytest.approx(0.0)


def test_g3_columns_equal_arm_and_null_vector():
    B = G["G3"].B
    arm = (P["G3_x_offset"] + P["G3_y_offset"]) * np.sin(np.deg2rad(45))
    assert np.allclose(np.abs(B[N]), arm)
    ns = null_space(B)
    assert ns.shape == (4, 1)
    v = ns[:, 0] / ns[0, 0]
    assert np.allclose(v, [1, 1, -1, -1])           # front pair forward, rear pair back
    assert np.allclose(B @ np.array([1, 1, -1, -1]), 0)


def test_rank_independent_of_scaling_but_condition_is_not():
    M1 = scaled_rows(G["G3"], [X, Y, N], 0.2)
    M2 = scaled_rows(G["G3"], [X, Y, N], 1.0)
    assert np.linalg.matrix_rank(M1) == np.linalg.matrix_rank(M2) == 3
    assert np.linalg.cond(M1) != pytest.approx(np.linalg.cond(M2))


@pytest.mark.parametrize("a", [1.0, 0.9, 0.6, 0.3, 0.0])
def test_g1_envelope_closed_form(a):
    lo, hi = yaw_envelope(G["G1"], np.array([a, 1.0]))
    assert hi == pytest.approx(l * (a * U - L))
    assert lo == pytest.approx(l * (a * L - U))


@pytest.mark.parametrize("a", [1.0, 0.9, 0.6, 0.3, 0.0])
def test_g2_envelope_closed_form(a):
    lo, hi = yaw_envelope(G["G2"], np.array([a, 1.0]))
    assert hi == pytest.approx(2 * l * min(a * U, -L), abs=1e-9)
    assert lo == pytest.approx(-2 * l * min(a * -L, U), abs=1e-9)


def test_g3_single_fault_symmetry():
    env = [yaw_envelope(G["G3"], np.where(np.arange(4) == j, 0.5, 1.0)) for j in range(4)]
    mags = sorted(round(v, 6) for e in env for v in np.abs(e))
    # each fault gives the same pair of magnitudes, possibly mirrored in sign
    assert len(set(mags)) <= 2


def test_lut_matches_direct_allocation():
    g = G["G3"]
    a_hat = np.array([0.5, 1, 1, 1.0])
    lut = YawLUT(g, a_hat, P["L_ref"], P["w_constraint"], n_max=60.0)
    for nd in [-47.3, -12.1, 0.0, 3.3, 25.7, 59.0]:
        f_direct = allocate(g, np.array([0, 0, nd]), a_hat, P["L_ref"], P["w_constraint"])
        assert np.allclose(lut(nd), f_direct, atol=0.05)   # N; grid step 0.075 N*m


def test_allocator_respects_bounds_both_signs():
    for g in G.values():
        for nd in (-1e3, 1e3):
            f = allocate(g, np.array([0, 0, nd]), np.ones(g.n), P["L_ref"], P["w_constraint"])
            assert np.all(f >= g.lb - 1e-9) and np.all(f <= g.ub + 1e-9)
