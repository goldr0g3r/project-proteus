"""Fault observability / identifiability and the effect on ML features (items 13, 14).

Online signals only: issued commands f_cmd (after allocation, before hidden loss),
gyro rate r_gyro = r_true + noise, and a causal healthy predictor r_pred driven by
issued commands through the NOMINAL model (with deliberate 10% parameter mismatch).

Residual R = r_gyro - r_pred.  Moment-level intuition:
    deficit(t) = sum_i b_N,i (a_i - 1) f_i(t) + d(t)
A loss on thruster s is separable from a constant load d only if f_s(t) varies
(regressor b_N,s f_s(t) not proportional to the constant regressor 1), and separable
from a loss on thruster j only if f_s(t) is not proportional to f_j(t).

Two excitation strategies are compared:
  passive:  whatever the closed loop produces for the maneuver (no extra signal)
  dither:   a zero-mean thrust pattern v producing no YAW on a healthy vehicle, added at 0.5 Hz.
            G1, G2: v = (1, 1) (common-mode, pure surge; for G2 a zero-mean surge oscillation);
            G3: v = null vector (1, 1, -1, -1)/2 (no X, Y or N at all on a healthy vehicle).
Detection statistic for dither: lock-in amplitude of R at the dither frequency over
each 2 s window (causal: uses past residuals and the known issued dither phase).
"""
from __future__ import annotations

import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from allocation import YawLUT, yaw_envelope
from dynamics import Arm, simulate
from geometry import N, build_geometries, load_params, null_space

OUT = Path(__file__).resolve().parents[1] / "results"
F_DIAG, WIN = 20.0, 40          # diagnostic rate (Hz) and window length (samples) = 2 s
DITHER_AMP, DITHER_F = 3.0, 0.5
MISMATCH = dict(J_eff=1.10, D1=0.90, D2=1.10, tau_lag=1.10)   # nominal/true ratios for the predictor


def healthy_predictor(log, g, p):
    """Causal open-loop rate predictor from issued commands (nominal B, mismatched params)."""
    J = p["J_eff"] * MISMATCH["J_eff"]
    D1, D2 = p["D1"] * MISMATCH["D1"], p["D2"] * MISMATCH["D2"]
    tau = p["tau_lag"] * MISMATCH["tau_lag"]
    Tc = log["t"][1] - log["t"][0]
    nsub = 10
    h = Tc / nsub
    f = log["f_cmd"][0].copy()
    r = 0.0
    out = np.zeros(len(log["t"]))
    for k in range(len(log["t"])):
        out[k] = r                              # prediction for sample k uses commands up to k-1
        u = log["f_cmd"][k]
        for _ in range(nsub):
            Nm = g.B[N] @ f
            r += h * (Nm - D1 * r - D2 * abs(r) * r) / J
            f += h * (u - f) / tau
    return out


def windows(log, g, p, rng, dither_phase=None):
    """Downsample to F_DIAG and cut non-overlapping 2 s windows after onset; return feature dicts."""
    ratio = p["f_ctrl"] / F_DIAG
    assert abs(ratio - round(ratio)) < 1e-9, "control rate must be an integer multiple of the diagnostic rate"
    step = int(round(ratio))
    r_gyro = log["r"] + rng.normal(0, p["gyro_noise_sd"], len(log["r"]))
    R = (r_gyro - healthy_predictor(log, g, p))[::step]
    t = log["t"][::step]
    fc = log["f_cmd"][::step]
    out = []
    for i0 in range(int(np.searchsorted(t, 17.0)), len(t) - WIN + 1, WIN):
        sl = slice(i0, i0 + WIN)
        Rw, Fw = R[sl], fc[sl]
        us, uo = Fw[:, g.suspect], np.delete(Fw, g.suspect, axis=1)
        phi = Fw * g.B[N]                        # yaw-moment regressors b_N,i f_i
        ps = phi[:, g.suspect]
        exc = np.std(ps)          # N*m; 0 = a loss on s looks exactly like a constant load in this window
        corr_other = max(abs(np.corrcoef(ps, phi[:, j])[0, 1]) if np.std(phi[:, j]) > 1e-9 and np.std(ps) > 1e-9 else 1.0
                         for j in range(g.n) if j != g.suspect)
        d = dict(t_end=t[sl][-1], mean_R=Rw.mean(), rms_R=np.sqrt(np.mean(Rw ** 2)),
                 std_us=us.std(), cov_us_R=np.cov(us, Rw, bias=True)[0, 1],
                 cov_uo_R=np.cov(uo[:, 0], Rw, bias=True)[0, 1],
                 exc_std_Nm=exc, corr_suspect_other=corr_other)
        if dither_phase is not None:
            s = np.sin(2 * np.pi * DITHER_F * t[sl])
            d["lockin"] = 2 * np.mean((Rw - Rw.mean()) * s)
        out.append(d)
    return out


def run():
    OUT.mkdir(exist_ok=True)
    p = load_params()
    G = build_geometries(p)
    rng = np.random.default_rng(20261217)
    rows, lockins = [], {}
    for g in G.values():
        healthy = yaw_envelope(g, np.ones(g.n))
        lut = YawLUT(g, np.ones(g.n), p["L_ref"], p["w_constraint"], 2.5 * healthy[1])
        if g.name in ("G1", "G2"):
            # same hardware: common-mode (pure surge) pattern. In G1 it is a true yaw-null-space
            # direction; in G2 it violates X = 0 instantaneously but has ZERO MEAN, so it causes a
            # bounded surge oscillation, not drift (amplitude computed in the summary).
            dvec = np.array([1.0, 1.0])
        else:
            v = null_space(g.B[g.ctrl_rows])[:, 0]
            dvec = v / np.max(np.abs(v))
        # (effectiveness, load fraction, faulted thruster index)
        cases = {"healthy_load": (1.0, 0.25, g.suspect), "loss30_noload": (0.7, 0.0, g.suspect),
                 "loss30_load": (0.7, 0.25, g.suspect), "healthy_load_steps": (1.0, 0.5, g.suspect),
                 "loss30_other_1": (0.7, 0.25, 1)}
        if g.n == 4:
            cases["loss30_other_2"] = (0.7, 0.25, 2)
            cases["loss30_other_3"] = (0.7, 0.25, 3)
        for excite in ("passive", "dither"):
            for case, (a_s, lf, idx) in cases.items():
                a = np.ones(g.n)
                a[idx] = a_s
                arm = Arm(excite) if excite == "passive" else Arm(excite, dither_vec=dvec, dither_amp=DITHER_AMP,
                                                                   dither_freq=DITHER_F)
                log = simulate(g, p, a, 15.0, -lf * healthy[1], lut, arm)
                ws = windows(log, g, p, rng, dither_phase=0.0 if excite == "dither" else None)
                for w in ws:
                    rows.append(dict(geometry=g.name, excitation=excite, case=case, **w))
                if excite == "dither":
                    lockins[(g.name, case)] = [w["lockin"] for w in ws]
    with open(OUT / "observability_windows.csv", "w", newline="") as fh:
        wr = csv.DictWriter(fh, fieldnames=sorted({k for r in rows for k in r}, key=lambda k: list(rows[0]).index(k) if k in rows[0] else 99))
        wr.writeheader()
        for r in rows:
            wr.writerow({k: (f"{v:.5f}" if isinstance(v, float) else v) for k, v in r.items()})
    summary(rows, G)
    plot(rows, lockins)


def summary(rows, G):
    L = ["# Observability and feature summary (generated by src/observability.py)\n",
         "Windows: non-overlapping 2 s (40 samples at 20 Hz) from 17 s to 60 s, maneuvers as in closed_loop.py, NOM-PID. "
         "Predictor has 10% parameter mismatch. exc = std of the suspect yaw regressor b_N,s f_s over the window in N·m (0 means a loss looks "
         "exactly like a constant load). corr = |correlation| between suspect and most-correlated other thruster regressor "
         "(1 means which-thruster is not identifiable from yaw alone). Lock-in = amplitude of the window-demeaned residual "
         "at the dither frequency. Cases loss30_other_k put the 30% loss on thruster index k instead of the named "
         "suspect (index 0); the SIGN of the lock-in shows which thrusters can be told apart.\n",
         "| Geo | excitation | case | windows | median std of suspect yaw regressor [N·m] | windows with std > 0.2 N·m | windows with corr>0.99 | corr(feature7, feature8) | median |lock-in| [rad/s] | median signed lock-in [rad/s] |",
         "|---|---|---|---|---|---|---|---|---|---|"]
    for gname in G:
        for exc in ("passive", "dither"):
            for case in ("healthy_load", "healthy_load_steps", "loss30_noload", "loss30_load",
                         "loss30_other_1", "loss30_other_2", "loss30_other_3"):
                rr = [r for r in rows if r["geometry"] == gname and r["excitation"] == exc and r["case"] == case]
                if not rr:
                    continue
                f7 = np.array([r["cov_us_R"] for r in rr])
                f8 = np.array([r["cov_uo_R"] for r in rr])
                c78 = np.corrcoef(f7, f8)[0, 1] if f7.std() > 0 and f8.std() > 0 else np.nan
                li = np.median([abs(r["lockin"]) for r in rr]) if "lockin" in rr[0] else np.nan
                lis = np.median([r["lockin"] for r in rr]) if "lockin" in rr[0] else np.nan
                L.append(f"| {gname} | {exc} | {case} | {len(rr)} | {np.median([r['exc_std_Nm'] for r in rr]):.3f} | "
                         f"{np.mean([r['exc_std_Nm'] > 0.2 for r in rr]):.0%} | "
                         f"{np.mean([r['corr_suspect_other'] > 0.99 for r in rr]):.0%} | {c78:+.3f} | "
                         + ("—" if np.isnan(li) else f"{li:.4f}") + " | "
                         + ("—" if np.isnan(lis) else f"{lis:+.4f}") + " |")
    p = load_params()
    w = 2 * np.pi * DITHER_F
    F_pk = 2 * DITHER_AMP
    # linearised surge response to a sinusoidal force F_pk sin(wt): |x| = F_pk / (w * |m_u j w + Xu|)
    x_amp = F_pk / (w * abs(1j * w * p["m_u"] + p["Xu"]))
    L += ["", f"G2 common-mode dither: peak surge force {F_pk:.1f} N at {DITHER_F} Hz -> surge position oscillation "
          f"amplitude about {100 * x_amp:.1f} cm (linearised, m_u = {p['m_u']} kg, Xu = {p['Xu']} N·s/m), zero mean drift."]
    (OUT / "observability_summary.md").write_text("\n".join(L) + "\n")


def plot(rows, lockins):
    fig, axes = plt.subplots(1, 2, figsize=(11, 4))
    for ax, gname in zip(axes, ("G2", "G3")):
        for i, (case, c) in enumerate((("healthy_load", "C2"), ("healthy_load_steps", "C2"),
                                       ("loss30_noload", "C3"), ("loss30_load", "C3"))):
            v = lockins.get((gname, case), [])
            ax.scatter(np.full(len(v), i) + np.random.default_rng(i).uniform(-0.15, 0.15, len(v)), v, c=c, s=14)
        ax.axhline(0, c="k", lw=0.6)
        ax.set_xticks(range(4), ["healthy\nload 25%", "healthy\nload 50%", "30% loss\nno load", "30% loss\nload 25%"], fontsize=8)
        ax.set_ylabel("lock-in amplitude of residual at 0.5 Hz [rad/s]")
        ax.set_title(f"{gname}: dither {DITHER_AMP} N at {DITHER_F} Hz, one dot per 2 s window", fontsize=9)
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(OUT / "fig_dither_lockin.png", dpi=130)
    plt.close(fig)

    fig, axes = plt.subplots(1, 3, figsize=(14, 4))
    for ax, gname in zip(axes, ("G1", "G2", "G3")):
        for case, c, mk in (("healthy_load", "C2", "o"), ("healthy_load_steps", "C2", "s"),
                            ("loss30_noload", "C3", "o"), ("loss30_load", "C3", "s")):
            rr = [r for r in rows if r["geometry"] == gname and r["excitation"] == "passive" and r["case"] == case]
            ax.scatter([r["mean_R"] for r in rr], [r["cov_us_R"] for r in rr], c=c, marker=mk, s=16, label=case)
        ax.set_xlabel("feature 1: mean R [rad/s]")
        ax.set_ylabel("feature 7: cov(u_suspect, R) [N·rad/s]")
        ax.set_title(f"{gname}, passive excitation", fontsize=9)
        ax.grid(alpha=0.3)
    axes[0].legend(fontsize=7)
    fig.tight_layout()
    fig.savefig(OUT / "fig_features_passive.png", dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    run()
    print((OUT / "observability_summary.md").read_text())
