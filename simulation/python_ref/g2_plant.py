"""Python reference of the G2 plant (D-003: cross-check only, never reported results).

Same equations as docs/SYSTEM_ARCHITECTURE.md section 2 and SR-PLT-01:
    psi' = r
    J r' = l*(a_p f_p - a_s f_s) + tau_ext - D1 r - D2 |r| r
    m u' = (a_p f_p + a_s f_s) - Xu u - Xuu |u| u
    n'   = u cos(psi),  e' = u sin(psi)
    T f' = sat(u_cmd) - f            (per thruster; sat = [-f_max_rev, f_max_fwd])
State x = [psi, r, u, n, e, f_p, f_s]. psi is continuous (not wrapped) in the plant.
Inputs are held constant over each step (zero-order hold); fixed-step RK4.
Pure Python, no numpy, so it runs in the repo's minimal dev environment.
"""
from __future__ import annotations

import math
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools" / "params"))
import proteus_params as pp  # noqa: E402

STATE = ("psi", "r", "u", "n", "e", "f_port", "f_stbd")


def plant_from_truth() -> dict[str, float]:
    t = pp.load_truth("g2")
    return {
        "l": t["geometry.half_width"], "f_fwd": t["thruster.f_max_fwd"],
        "f_rev": t["thruster.f_max_rev"], "T": t["thruster.tau_lag"],
        "J": t["yaw.J_eff"], "D1": t["yaw.D1"], "D2": t["yaw.D2"],
        "m": t["surge.m_u"], "Xu": t["surge.X_u"], "Xuu": t["surge.X_uu"],
    }


def sat(cmd: float, p: dict) -> float:
    return min(max(cmd, -p["f_rev"]), p["f_fwd"])


def deriv(x, inp, p):
    psi, r, u, _n, _e, fp, fs = x
    up, us, ap, as_, tau = inp
    fep, fes = ap * fp, as_ * fs
    moment = p["l"] * fep - p["l"] * fes + tau
    return [
        r,
        (moment - p["D1"] * r - p["D2"] * abs(r) * r) / p["J"],
        (fep + fes - p["Xu"] * u - p["Xuu"] * abs(u) * u) / p["m"],
        u * math.cos(psi),
        u * math.sin(psi),
        (sat(up, p) - fp) / p["T"],
        (sat(us, p) - fs) / p["T"],
    ]


def rk4(x, inp, p, dt):
    k1 = deriv(x, inp, p)
    k2 = deriv([a + 0.5 * dt * b for a, b in zip(x, k1)], inp, p)
    k3 = deriv([a + 0.5 * dt * b for a, b in zip(x, k2)], inp, p)
    k4 = deriv([a + dt * b for a, b in zip(x, k3)], inp, p)
    return [a + dt / 6.0 * (b + 2 * c + 2 * d + e) for a, b, c, d, e in zip(x, k1, k2, k3, k4)]


def inputs_at(t: float, segments: list[dict]) -> tuple:
    seg = segments[0]
    for s in segments:
        if t + 1e-12 >= s["t"]:
            seg = s
    return (seg["u_port"], seg["u_stbd"], seg["a_port"], seg["a_stbd"], seg["tau_ext"])


def simulate(scenario: dict, p: dict, dt: float) -> list[dict]:
    """Rows of t, inputs, states and effective forces, sampled every step."""
    n_steps = round(scenario["t_end"] / dt)
    x = [0.0] * len(STATE)
    rows = []
    for k in range(n_steps + 1):
        t = k * dt
        inp = inputs_at(t, scenario["segments"])
        row = {"t": t, "u_port_cmd": inp[0], "u_stbd_cmd": inp[1], "a_port": inp[2],
               "a_stbd": inp[3], "tau_ext": inp[4]}
        row.update(dict(zip(STATE, x)))
        row["fe_port"], row["fe_stbd"] = inp[2] * x[5], inp[3] * x[6]
        rows.append(row)
        if k < n_steps:
            x = rk4(x, inp, p, dt)
    return rows
