"""Heading estimation feasibility: S1 gyro only, S2 gyro + camera yaw rate, S3 gyro + target-referenced heading.

Closed loop (G1, healthy, nominal PID, no load) with the controller fed the ESTIMATED
heading and rate; the score is the TRUE heading error.  Gyro bias step at 15 s.

Synthetic camera (assumed performance, NOT an image-processing result):
  capture every 1/f_cam s; available cam_delay s later.
  rate:    r_vis = (psi(t_k) - psi(t_k - 1/f_cam)) * f_cam + noise   -> camera-only, no gyro used
  heading: psi_vis = psi(t_k) + noise, valid only while the stationary target at heading 0
           is inside the FOV: |psi| < hfov/2 - margin  (S3)
  outage:  optional interval where every camera sample is invalid (never a zero rate).

Estimators (all causal):
  S1: psi_hat = psi0 + sum(r_gyro dt)
  S2: bias b_hat updated on each valid visual-rate sample:
        b_hat += K (gyro_avg - r_vis - b_hat)
      'aligned'   gyro_avg = mean gyro over the SAME capture interval (looked up in a buffer)
      'unaligned' gyro_avg = mean gyro over the last 1/f_cam s at ARRIVAL time (ignores delay)
      psi_hat integrates (r_gyro - b_hat).  No absolute reference: heading error still random-walks.
  S3: 2-state Kalman filter x = [psi, b], gyro as input; delayed psi_vis compared with the
      estimate stored at capture time, correction applied to the current state.
The visual signals are independent of the gyro; the FUSED S3 heading is not, so any B5
cross-check must use r_vis / psi_vis directly, never the fused estimate.
"""
from __future__ import annotations

import csv
from collections import deque
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from allocation import YawLUT
from dynamics import Arm, simulate, wrap
from geometry import build_geometries, load_params

OUT = Path(__file__).resolve().parents[1] / "results"
BIAS_T = 15.0


class Estimator:
    def __init__(self, p, mode, bias, outage=None, aligned=True, delay=None, seed=1):
        self.p, self.mode, self.bias, self.outage, self.aligned = p, mode, bias, outage, aligned
        self.delay = p["cam_delay"] if delay is None else delay
        self.rng = np.random.default_rng(seed)
        self.Tc = 1.0 / p["f_ctrl"]
        self.Tcam = 1.0 / p["f_cam"]
        self.psi_hat, self.b_hat = 0.0, 0.0
        self.P = np.diag([1e-4, 1e-4])
        self.gyro_hist = deque(maxlen=int(2.0 / self.Tc))      # (t, r_gyro)
        self.est_hist = deque(maxlen=int(2.0 / self.Tc))       # (t, psi_hat)
        self.true_hist = deque(maxlen=int(2.0 / self.Tc))      # (t, psi_true), for synthetic capture only
        self.pending = deque()                                 # (t_avail, t_cap, r_vis, psi_vis, valid_h)
        self.next_cap = self.Tcam
        self.log = {"t": [], "b_hat": [], "psi_hat": [], "psi_true": [], "vis_valid": []}
        self.K_bias = 0.05

    def cam_valid(self, t):
        return not (self.outage and self.outage[0] <= t < self.outage[1])

    def __call__(self, t, psi, r):
        p = self.p
        b = self.bias if t >= BIAS_T else 0.0
        r_g = r + b + self.rng.normal(0, p["gyro_noise_sd"])
        self.gyro_hist.append((t, r_g))
        self.true_hist.append((t, psi))
        # --- synthetic camera capture (uses truth to SYNTHESISE a measurement only)
        valid_now = False
        if t >= self.next_cap - 1e-9:
            self.next_cap += self.Tcam
            if self.cam_valid(t):
                psi_prev = np.interp(t - self.Tcam, [h[0] for h in self.true_hist], [h[1] for h in self.true_hist])
                r_vis = wrap(psi - psi_prev) / self.Tcam + self.rng.normal(0, p["cam_rate_noise_sd"])
                in_fov = abs(wrap(psi)) < np.deg2rad(p["cam_hfov"] / 2 - p["target_margin"])
                psi_vis = wrap(psi + self.rng.normal(0, p["cam_head_noise_sd"]))
                self.pending.append((t + self.delay, t, r_vis, psi_vis, in_fov))
        # --- propagate estimate with gyro
        if self.mode == "S1":
            self.psi_hat = wrap(self.psi_hat + self.Tc * r_g)
        elif self.mode == "S2":
            self.psi_hat = wrap(self.psi_hat + self.Tc * (r_g - self.b_hat))
        else:  # S3 KF predict
            self.psi_hat = wrap(self.psi_hat + self.Tc * (r_g - self.b_hat))
            F = np.array([[1, -self.Tc], [0, 1]])
            Q = np.diag([(p["gyro_noise_sd"] * self.Tc) ** 2 * 4, (1e-4) ** 2 * self.Tc])
            self.P = F @ self.P @ F.T + Q
        self.est_hist.append((t, self.psi_hat))
        # --- consume visual samples that have arrived
        while self.pending and self.pending[0][0] <= t + 1e-9:
            valid_now = True
            _, t_cap, r_vis, psi_vis, in_fov = self.pending.popleft()
            ts = np.array([h[0] for h in self.gyro_hist])
            gs = np.array([h[1] for h in self.gyro_hist])
            if self.aligned:
                m = (ts > t_cap - self.Tcam + 1e-9) & (ts <= t_cap + 1e-9)
            else:
                m = (ts > t - self.Tcam + 1e-9) & (ts <= t + 1e-9)
            if self.mode == "S2" and m.any():
                self.b_hat += self.K_bias * (gs[m].mean() - r_vis - self.b_hat)
            if self.mode == "S3" and in_fov:
                te = np.array([h[0] for h in self.est_hist])
                pe = np.array([h[1] for h in self.est_hist])
                psi_at_cap = pe[np.argmin(np.abs(te - t_cap))]
                innov = wrap(psi_vis - psi_at_cap)
                H = np.array([[1.0, 0.0]])
                Rm = p["cam_head_noise_sd"] ** 2
                S = H @ self.P @ H.T + Rm
                K = (self.P @ H.T) / S
                self.psi_hat = wrap(self.psi_hat + K[0, 0] * innov)
                self.b_hat += K[1, 0] * innov
                self.P = (np.eye(2) - K @ H) @ self.P
        r_hat = r_g - (self.b_hat if self.mode != "S1" else 0.0)
        for k, v in (("t", t), ("b_hat", self.b_hat), ("psi_hat", self.psi_hat), ("psi_true", psi), ("vis_valid", valid_now)):
            self.log[k].append(v)
        return self.psi_hat, r_hat


CASES = [
    # name, mode, bias, outage, aligned, delay
    ("S1 gyro only", "S1", None, None, True, None),
    ("S2 aligned", "S2", None, None, True, None),
    ("S2 unaligned", "S2", None, None, False, None),
    ("S2 aligned, outage 20-35 s", "S2", None, (20.0, 35.0), True, None),
    ("S2 aligned, delay 0.3 s", "S2", None, None, True, 0.3),
    ("S2 unaligned, delay 0.3 s", "S2", None, None, False, 0.3),
    ("S3 target heading", "S3", None, None, True, None),
    ("S3 target, outage 20-35 s", "S3", None, (20.0, 35.0), True, None),
]


def run():
    OUT.mkdir(exist_ok=True)
    p = load_params()
    g = build_geometries(p)["G1"]
    lut = YawLUT(g, np.ones(g.n), p["L_ref"], p["w_constraint"], 35.0)
    rows, logs = [], {}
    seeds = range(1, 9)
    for bias in (p["gyro_bias_step"], 0.0):
        for name, mode, _, outage, aligned, delay in CASES:
            per_seed = []
            for seed in seeds:
                est = Estimator(p, mode, bias, outage=outage, aligned=aligned, delay=delay, seed=seed)
                log = simulate(g, p, np.ones(g.n), 1e9, 0.0, lut, Arm("NOM-PID"), heading_source=est)
                t = log["t"]
                m = t >= BIAS_T
                est_err = np.rad2deg(wrap(log["psi_hat"] - log["psi"]))
                ctl_err = np.rad2deg(wrap(log["psi_ref"] - log["psi"]))
                b_hat = np.array(est.log["b_hat"])
                per_seed.append(dict(est_rmse_deg=np.sqrt(np.mean(est_err[m] ** 2)),
                                     est_final_abs_deg=abs(est_err[-1]),
                                     true_ctl_rmse_deg=np.sqrt(np.mean(ctl_err[m] ** 2)),
                                     b_hat_late_mean=b_hat[t > 50].mean(),
                                     b_hat_max_abs=np.max(np.abs(b_hat))))
                if seed == 1:
                    logs[(name, bias)] = (log, est)
            row = dict(case=name, bias=bias, n_seeds=len(per_seed))
            for k in per_seed[0]:
                v = np.array([d[k] for d in per_seed])
                row[k + "_mean"], row[k + "_sd"] = float(v.mean()), float(v.std(ddof=1))
            rows.append(row)
    with open(OUT / "sensing_table.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        for r in rows:
            w.writerow({k: (f"{v:.5f}" if isinstance(v, float) else v) for k, v in r.items()})
    L = ["# Heading sensing summary (generated by src/sensing.py)\n",
         f"G1 healthy, nominal PID, no load. Gyro bias step {p['gyro_bias_step']} rad/s at {BIAS_T} s (or 0 for control runs). "
         f"Camera {p['f_cam']} Hz, delay {p['cam_delay']} s unless stated. Target visible only for |psi| < "
         f"{p['cam_hfov']/2 - p['target_margin']:.0f} deg. Metrics from {BIAS_T} s to 60 s.\n",
         "Values are mean ± SD over 8 noise seeds.\n",
         "| case | bias [rad/s] | heading-estimate RMSE [deg] | |final estimate error| [deg] | true control RMSE [deg] | b_hat mean 50-60 s [rad/s] | max |b_hat| [rad/s] |",
         "|---|---|---|---|---|---|---|"]
    def ms(r, k, f="{:.2f}"):
        return f"{f.format(r[k + '_mean'])} ± {f.format(r[k + '_sd'])}"
    for r in rows:
        L.append(f"| {r['case']} | {r['bias']:.3f} | {ms(r, 'est_rmse_deg')} | {ms(r, 'est_final_abs_deg')} | "
                 f"{ms(r, 'true_ctl_rmse_deg')} | {ms(r, 'b_hat_late_mean', '{:+.4f}')} | {ms(r, 'b_hat_max_abs', '{:.4f}')} |")
    (OUT / "sensing_summary.md").write_text("\n".join(L) + "\n")
    plot(logs, p)
    return rows


def plot(logs, p):
    fig, axes = plt.subplots(2, 1, figsize=(11, 7), sharex=True)
    for name, c in (("S1 gyro only", "C3"), ("S2 aligned", "C0"), ("S2 aligned, outage 20-35 s", "C9"),
                    ("S3 target heading", "C2"), ("S3 target, outage 20-35 s", "C8")):
        log, est = logs[(name, p["gyro_bias_step"])]
        axes[0].plot(log["t"], np.rad2deg(wrap(log["psi_hat"] - log["psi"])), c=c, label=name)
    axes[0].axvspan(20, 35, color="0.9", zorder=0)
    axes[0].axvline(BIAS_T, c="k", ls=":")
    axes[0].set_ylabel("heading estimate error [deg]")
    axes[0].set_title(f"Seed 1. Gyro bias {p['gyro_bias_step']} rad/s from {BIAS_T} s (gray: camera outage in outage cases)", fontsize=9)
    axes[0].legend(fontsize=7)
    for name, c in (("S2 aligned", "C0"), ("S2 unaligned", "C3"), ("S2 aligned, delay 0.3 s", "C1"),
                    ("S2 unaligned, delay 0.3 s", "C4")):
        _, est = logs[(name, 0.0)]
        axes[1].plot(est.log["t"], est.log["b_hat"], c=c, label=name)
    log, _ = logs[("S2 aligned", 0.0)]
    ax2 = axes[1].twinx()
    ax2.plot(log["t"], log["r"], c="0.6", lw=0.8)
    ax2.set_ylabel("true yaw rate [rad/s] (gray)")
    axes[1].set_ylabel("estimated gyro bias b_hat [rad/s]")
    axes[1].set_title("Seed 1. NO bias present: false bias from unaligned or delayed visual rate during turns", fontsize=9)
    axes[1].set_xlabel("time [s]")
    axes[1].legend(fontsize=7, loc="upper left")
    for ax in axes:
        ax.grid(alpha=0.3)
    fig.tight_layout()
    fig.savefig(OUT / "fig_sensing.png", dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    run()
    print((OUT / "sensing_summary.md").read_text())
