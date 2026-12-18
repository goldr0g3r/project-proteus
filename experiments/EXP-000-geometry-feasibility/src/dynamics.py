"""Smallest reference model for the closed-loop question (NOT the authoritative plant).

Planar, decoupled, low-speed model:
    psi_dot = r
    J r_dot = N_act + tau_ext - D1 r - D2 |r| r
    m_u u_dot = X_act - Xu u - Xuu |u| u
    m_v v_dot = Y_act - Yv v - Yvv |v| v
    x_dot = u cos(psi) - v sin(psi),  y_dot = u sin(psi) + v cos(psi)   (NED)
    T f_dot = f_cmd - f            (per thruster, f_cmd bounded by allocator)
    [X_act, Y_act, N_act] = B diag(a_true) f      (hidden loss on lagged force)

Limitations (state them in the viva): no Coriolis/centripetal or Munk moment
coupling (terms like m_u*u*r and (m_u - m_v)*u*v are dropped), no current
as relative velocity, constant prescribed external yaw moment, ideal sensing
(true psi and r) in this module. Yaw results are the meaningful output; surge/sway
drift numbers are indicative of the size of unintended motion only.

Controller: PID on wrapped heading error with conditional-integration anti-windup,
reference from a critically damped 2nd-order prefilter, run at f_ctrl with
zero-order hold. Allocation: YawLUT (bounded least squares, see allocation.py).
"""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from allocation import YawLUT
from geometry import N, X, Y, Geometry


def wrap(a):
    return np.arctan2(np.sin(a), np.cos(a))


def ref_schedule(t: float) -> float:
    """hold 0 -> +60 deg -> reversal to -60 deg -> back to 0."""
    if t < 5:
        return 0.0
    if t < 25:
        return np.deg2rad(60)
    if t < 45:
        return np.deg2rad(-60)
    return 0.0


@dataclass
class Arm:
    name: str
    ki_on: bool = True
    switch_to: YawLUT | None = None     # allocator after the switch (None = keep nominal)
    switch_time: float = np.inf
    dither_vec: np.ndarray | None = None  # thrust pattern added to the allocation (issued, so causal)
    dither_amp: float = 0.0               # N
    dither_freq: float = 0.0              # Hz
    bumpless: bool = True                 # re-initialise integrator at the allocator switch
    a_hat: np.ndarray | None = None       # effectiveness belief of the switched-to allocator (for bumpless)


def simulate(g: Geometry, p: dict, a_true_after: np.ndarray, onset: float, load: float,
             lut_nom: YawLUT, arm: Arm, dt: float | None = None, t_end: float | None = None,
             heading_source=None):
    """Returns dict of logged arrays at control rate.

    heading_source(t, psi_true, r_true, state) -> (psi_hat, r_hat), optional; defaults to truth.
    """
    dt = dt or p["dt"]
    t_end = t_end or p["t_end"]
    Tc = 1.0 / p["f_ctrl"]
    sub = int(round(Tc / dt))
    J, D1, D2 = p["J_eff"], p["D1"], p["D2"]
    tau = p["tau_lag"]
    Kp, Kd, Ki = p["Kp"], p["Kd"], (p["Ki"] if arm.ki_on else 0.0)
    wr = p["ref_omega"]

    n = g.n
    s = np.zeros(6 + n)          # psi, r, u, v, xn, yn, f...
    a_healthy = np.ones(n)
    psi_r, psi_r_dot = 0.0, 0.0
    integ = 0.0
    nsteps = int(round(t_end / Tc))
    log = {k: np.zeros(nsteps) for k in
           ("t", "psi", "r", "psi_ref", "psi_cmd", "tau_d", "N_act", "X_act", "Y_act", "xn", "yn", "sat", "psi_hat", "r_hat")}
    log["f_cmd"] = np.zeros((nsteps, n))

    def deriv(s, f_cmd, a):
        psi, r, u, v = s[0], s[1], s[2], s[3]
        f = s[6:]
        w = (g.B * a) @ f
        ds = np.empty_like(s)
        ds[0] = r
        ds[1] = (w[N] + load - D1 * r - D2 * abs(r) * r) / J
        ds[2] = (w[X] - p["Xu"] * u - p["Xuu"] * abs(u) * u) / p["m_u"]
        ds[3] = (w[Y] - p["Yv"] * v - p["Yvv"] * abs(v) * v) / p["m_v"]
        ds[4] = u * np.cos(psi) - v * np.sin(psi)
        ds[5] = u * np.sin(psi) + v * np.cos(psi)
        ds[6:] = (f_cmd - f) / tau
        return ds

    n_cap = abs(lut_nom.grid[-1])
    # Initial condition = trimmed steady state under the constant load (healthy vehicle).
    # This is a SIMULATION initial condition, not information given to online code; it stands
    # for "the vehicle settled before the scored part of the episode". Scoring starts at onset.
    if Ki > 0:
        integ = -load / Ki
    s[6:] = lut_nom(-load)
    for k in range(nsteps):
        t = k * Tc
        a = a_true_after if t >= onset else a_healthy
        lut = arm.switch_to if (arm.switch_to is not None and t >= arm.switch_time) else lut_nom
        # --- sensing
        if heading_source is None:
            psi_hat, r_hat = s[0], s[1]
        else:
            psi_hat, r_hat = heading_source(t, s[0], s[1])
        # --- reference prefilter (critically damped, discrete Euler at control rate)
        cmd = ref_schedule(t)
        psi_r_dd = wr * wr * wrap(cmd - psi_r) - 2 * wr * psi_r_dot
        psi_r += Tc * psi_r_dot
        psi_r_dot += Tc * psi_r_dd
        # --- bumpless transfer at the allocator switch (causal: uses only the belief a_hat and
        # the previously issued command). Keep the yaw moment the supervisor BELIEVES is produced
        # unchanged: N_believed_before = (B diag(a_hat) f_prev)_N, then set the integrator so the
        # new demand equals it.
        if (arm.switch_to is not None and arm.bumpless and Ki > 0 and arm.a_hat is not None
                and k > 0 and abs(t - arm.switch_time) < 0.5 * Tc):
            n_before = float((g.B[N] * arm.a_hat) @ log["f_cmd"][k - 1])
            integ += (n_before - log["tau_d"][k - 1]) / Ki
        # --- PID
        e = wrap(psi_r - psi_hat)
        tau_d = Kp * e + Kd * (psi_r_dot - r_hat) + Ki * integ
        tau_d = float(np.clip(tau_d, -n_cap, n_cap))
        believed = lut.believed_yaw(tau_d)
        excess = tau_d - believed
        saturated = abs(excess) > 1e-3 * max(1.0, abs(tau_d))
        if Ki > 0 and not (saturated and np.sign(e) == np.sign(excess)):
            integ += Tc * e
        f_cmd = lut(tau_d)
        if arm.dither_vec is not None and arm.dither_amp > 0:
            f_cmd = np.clip(f_cmd + arm.dither_amp * np.sin(2 * np.pi * arm.dither_freq * t) * arm.dither_vec,
                            g.lb, g.ub)
        # --- log
        w = (g.B * a) @ s[6:]
        log["t"][k], log["psi"][k], log["r"][k] = t, s[0], s[1]
        log["psi_ref"][k], log["psi_cmd"][k], log["tau_d"][k] = psi_r, cmd, tau_d
        log["N_act"][k], log["X_act"][k], log["Y_act"][k] = w[N], w[X], w[Y]
        log["xn"][k], log["yn"][k] = s[4], s[5]
        log["sat"][k] = float(np.any(f_cmd >= g.ub - 1e-6) or np.any(f_cmd <= g.lb + 1e-6))
        log["psi_hat"][k], log["r_hat"][k] = psi_hat, r_hat
        log["f_cmd"][k] = f_cmd
        # --- integrate plant over one control period (RK4, ZOH command)
        for _ in range(sub):
            k1 = deriv(s, f_cmd, a)
            k2 = deriv(s + 0.5 * dt * k1, f_cmd, a)
            k3 = deriv(s + 0.5 * dt * k2, f_cmd, a)
            k4 = deriv(s + dt * k3, f_cmd, a)
            s = s + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
    return log


def metrics(log, onset: float, band_deg: float = 5.0) -> dict:
    t = log["t"]
    e = np.rad2deg(wrap(log["psi_ref"] - log["psi"]))           # TRUE heading error
    m = t >= onset
    hold = (t >= onset) & (t < 25)
    rev = (t >= 25) & (t < 45)
    i0 = np.argmax(m)
    drift = np.hypot(log["xn"][-1] - log["xn"][i0], log["yn"][-1] - log["yn"][i0])
    return dict(
        rmse_deg=float(np.sqrt(np.mean(e[m] ** 2))),
        peak_after_onset_deg=float(np.max(np.abs(e[hold]))) if hold.any() else np.nan,
        peak_reversal_deg=float(np.max(np.abs(e[rev]))),
        in_band_frac=float(np.mean(np.abs(e[m]) < band_deg)),
        X_rms=float(np.sqrt(np.mean(log["X_act"][m] ** 2))),
        Y_rms=float(np.sqrt(np.mean(log["Y_act"][m] ** 2))),
        drift_m=float(drift),
        sat_frac=float(np.mean(log["sat"][m])),
    )
