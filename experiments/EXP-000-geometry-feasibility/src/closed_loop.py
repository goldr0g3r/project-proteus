"""Dynamic closed-loop recovery: does conventional feedback + nominal allocation already
recover as well as fault-aware allocation?  (items 11, 12 and the dynamic half of 6-10)

Scenario: hold 0 -> +60 deg at 5 s -> fault onset at 15 s (during the +60 deg hold)
-> reversal to -60 deg at 25 s -> back to 0 at 45 s -> end 60 s.
Constant external yaw moment of -load_frac * (healthy +yaw authority), i.e. it pushes
the nose to port, so holding heading needs the suspect (port-side) thrusters.

Arms (all share gains, limits, reference and exogenous load):
  NOM-PD      nominal allocator, no integral action         (weak baseline, shown for context only)
  NOM-PID     nominal allocator, PID with anti-windup        (the conventional baseline)
  FA-oracle   switch to fault-aware allocator with TRUE a at onset + 2 s (privileged upper bound)
              (all switching arms use bumpless integrator re-initialisation, see dynamics.py)
  FA-fixed    switch to fault-aware allocator assuming a_hat = 0.5 (no severity estimate available)
  FA-relax    G2 only: oracle a, surge constraint dropped (A2 'degrade' option: yaw over surge)
  WRONG       healthy plant, FA-fixed switched in at 17 s (cost of a false reallocation)

Ideal sensing (true psi, r): this isolates allocation; sensing is studied in sensing.py.
"""
from __future__ import annotations

import csv
import time
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from allocation import YawLUT, yaw_envelope
from dynamics import Arm, metrics, simulate
from geometry import build_geometries, load_params

OUT = Path(__file__).resolve().parents[1] / "results"
ONSET, DIAG_DELAY, A_FIXED = 15.0, 2.0, 0.5


def luts_for(g, p, n_cap):
    cache = {}

    def a_vec(a_hat_s):
        a_hat = np.ones(g.n)
        a_hat[g.suspect] = a_hat_s
        return a_hat

    def get(a_hat_s, constrained=None):
        key = (round(a_hat_s, 4), tuple(constrained) if constrained is not None else None)
        if key not in cache:
            cache[key] = YawLUT(g, a_vec(a_hat_s), p["L_ref"], p["w_constraint"], n_cap, constrained=constrained)
        return cache[key]
    get.a_vec = a_vec
    return get


GAIN_CASES = {
    "": {},                                            # nominal design, omega_n = 4 rad/s
    "_wn2": {"Kp": 1.40, "Kd": 0.62, "Ki": 0.56},     # sensitivity: omega_n = 2 rad/s (same formulas)
}


def run(verbose=True, tag=""):
    global OUT
    base_out = Path(__file__).resolve().parents[1] / "results"
    OUT = base_out / ("gain_sensitivity" + tag) if tag else base_out
    OUT.mkdir(parents=True, exist_ok=True)
    p = load_params()
    p.update(GAIN_CASES[tag])
    G = build_geometries(p)
    rows, traces = [], {}
    t0 = time.time()
    for g in G.values():
        healthy = yaw_envelope(g, np.ones(g.n))
        n_cap = 2.5 * max(abs(healthy[0]), healthy[1])
        get = luts_for(g, p, n_cap)
        lut_nom = get(1.0)
        for lf in p["load_fractions"]:
            load = -lf * healthy[1]
            for loss in p["loss_levels"]:
                a = np.ones(g.n)
                a[g.suspect] = 1 - loss
                env = yaw_envelope(g, a)
                # necessary (not sufficient) static condition: the steady load fits strictly inside the
                # fault-aware envelope AND some authority remains in both directions for maneuvers
                feasible = (env[1] > abs(load) + 1e-6) and (env[0] < -1e-6)
                arms = [Arm("NOM-PD", ki_on=False), Arm("NOM-PID"),
                        Arm("FA-oracle", switch_to=get(1 - loss), switch_time=ONSET + DIAG_DELAY, a_hat=get.a_vec(1 - loss)),
                        Arm("FA-fixed", switch_to=get(A_FIXED), switch_time=ONSET + DIAG_DELAY, a_hat=get.a_vec(A_FIXED))]
                if g.name == "G2":
                    arms.append(Arm("FA-relax", switch_to=get(1 - loss, constrained=[]),
                                    switch_time=ONSET + DIAG_DELAY, a_hat=get.a_vec(1 - loss)))
                for arm in arms:
                    log = simulate(g, p, a, ONSET, load, lut_nom, arm)
                    m = metrics(log, ONSET)
                    rows.append(dict(geometry=g.name, load_frac=lf, load_Nm=load, loss=loss, arm=arm.name,
                                     static_feasible=feasible, **m))
                    if lf == 0.5 and loss in (0.5, 1.0):
                        traces[(g.name, loss, arm.name)] = log
            # false reallocation on a healthy vehicle
            log = simulate(g, p, np.ones(g.n), ONSET, load, lut_nom,
                           Arm("WRONG", switch_to=get(A_FIXED), switch_time=ONSET + DIAG_DELAY, a_hat=get.a_vec(A_FIXED)))
            rows.append(dict(geometry=g.name, load_frac=lf, load_Nm=load, loss=0.0, arm="WRONG",
                             static_feasible=True, **metrics(log, ONSET)))
            if lf == 0.5:
                traces[(g.name, 0.0, "WRONG")] = log
        if verbose:
            print(f"{g.name} done, {time.time() - t0:.0f} s")

    with open(OUT / "closed_loop_table.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        for r in rows:
            w.writerow({k: (f"{v:.4f}" if isinstance(v, float) else v) for k, v in r.items()})
    summary(rows)
    plots(rows, traces)
    return rows


def pick(rows, **kw):
    out = [r for r in rows if all(r[k] == v for k, v in kw.items())]
    return out[0] if out else None


def summary(rows):
    L = ["# Closed-loop summary (generated by src/closed_loop.py)\n",
         f"Fault onset {ONSET} s; fault-aware switch at {ONSET + DIAG_DELAY} s (assumed diagnosis delay). "
         "True wrapped heading error vs prefiltered reference, evaluated from onset to 60 s. "
         "Ideal sensing. 'feasible' = steady load strictly inside the fault-aware static envelope with some authority left in both directions (necessary, not sufficient).\n"]
    for lf in (0.25, 0.5):
        L += [f"\n## Load = {lf:.0%} of healthy +yaw authority\n",
              "| Geo | loss | feasible | arm | RMSE [deg] | peak after onset [deg] | peak in reversal [deg] | in ±5° band | X rms [N] | Y rms [N] | drift [m] | sat. frac |",
              "|---|---|---|---|---|---|---|---|---|---|---|---|"]
        for r in rows:
            if r["load_frac"] != lf or r["arm"] == "WRONG":
                continue
            L.append(f"| {r['geometry']} | {r['loss']:.0%} | {'yes' if r['static_feasible'] else 'NO'} | {r['arm']} | "
                     f"{r['rmse_deg']:.2f} | {r['peak_after_onset_deg']:.2f} | {r['peak_reversal_deg']:.2f} | "
                     f"{r['in_band_frac']:.0%} | {r['X_rms']:.2f} | {r['Y_rms']:.2f} | {r['drift_m']:.2f} | {r['sat_frac']:.0%} |")
    L += ["\n## Cost of a wrong reallocation (healthy vehicle, FA-fixed a_hat = 0.5 switched in at 17 s)\n",
          "| Geo | load | arm | RMSE [deg] | peak in reversal [deg] | in band | X rms [N] | Y rms [N] | drift [m] | vs NOM-PID healthy: ΔRMSE, ΔX rms, ΔY rms |",
          "|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        if r["arm"] != "WRONG":
            continue
        base = pick(rows, geometry=r["geometry"], load_frac=r["load_frac"], loss=0.0, arm="NOM-PID")
        L.append(f"| {r['geometry']} | {r['load_frac']:.0%} | WRONG | {r['rmse_deg']:.2f} | {r['peak_reversal_deg']:.2f} | "
                 f"{r['in_band_frac']:.0%} | {r['X_rms']:.2f} | {r['Y_rms']:.2f} | {r['drift_m']:.2f} | "
                 f"{r['rmse_deg']-base['rmse_deg']:+.2f}, {r['X_rms']-base['X_rms']:+.2f}, {r['Y_rms']-base['Y_rms']:+.2f} |")
    (OUT / "closed_loop_summary.md").write_text("\n".join(L) + "\n")


def plots(rows, traces):
    geos = ["G1", "G2", "G3"]
    fig, axes = plt.subplots(2, 3, figsize=(15, 7.5))
    for j, gname in enumerate(geos):
        for arm, c in (("NOM-PID", "C3"), ("FA-oracle", "C0"), ("FA-fixed", "C1"), ("NOM-PD", "0.6"), ("FA-relax", "C2")):
            rr = sorted([r for r in rows if r["geometry"] == gname and r["arm"] == arm and r["load_frac"] == 0.5],
                        key=lambda r: r["loss"])
            if not rr:
                continue
            loss = [100 * r["loss"] for r in rr]
            axes[0, j].plot(loss, [r["rmse_deg"] for r in rr], "o-", c=c, label=arm)
            axes[1, j].plot(loss, [np.hypot(r["X_rms"], r["Y_rms"]) for r in rr], "o-", c=c, label=arm)
        axes[0, j].set_title(f"{gname}, load 50% of healthy authority", fontsize=9)
        axes[0, j].set_ylabel("true heading RMSE after onset [deg]")
        axes[0, j].set_yscale("log")
        axes[1, j].set_ylabel("unintended planar force rms [N]")
        for ax in axes[:, j]:
            ax.set_xlabel("loss on suspect [%]")
            ax.grid(alpha=0.3)
        axes[0, j].legend(fontsize=7)
    fig.suptitle("Closed loop: nominal allocation + PID vs fault-aware allocation")
    fig.tight_layout()
    fig.savefig(OUT / "fig_closed_loop_vs_loss.png", dpi=130)
    plt.close(fig)

    for loss in (0.5, 1.0):
        fig, axes = plt.subplots(3, 3, figsize=(15, 9), sharex=True)
        for j, gname in enumerate(geos):
            for arm, c in (("NOM-PD", "0.6"), ("NOM-PID", "C3"), ("FA-oracle", "C0"), ("FA-fixed", "C1"), ("FA-relax", "C2")):
                log = traces.get((gname, loss, arm))
                if log is None:
                    continue
                t = log["t"]
                axes[0, j].plot(t, np.rad2deg(log["psi"]), c=c, label=arm)
                axes[1, j].plot(t, np.rad2deg(np.arctan2(np.sin(log["psi_ref"] - log["psi"]), np.cos(log["psi_ref"] - log["psi"]))), c=c)
                axes[2, j].plot(t, np.hypot(log["X_act"], log["Y_act"]), c=c)
            log = traces[(gname, loss, "NOM-PID")]
            axes[0, j].plot(log["t"], np.rad2deg(log["psi_ref"]), "k--", lw=0.8, label="reference")
            axes[0, j].set_title(f"{gname}, loss {loss:.0%}, load 50%", fontsize=9)
            axes[1, j].set_ylim(-60, 60)
            for ax in axes[:, j]:
                ax.axvline(ONSET, c="k", lw=0.6, ls=":")
                ax.axvline(ONSET + DIAG_DELAY, c="C0", lw=0.6, ls=":")
                ax.grid(alpha=0.3)
            axes[2, j].set_xlabel("time [s]")
        axes[0, 0].set_ylabel("true heading [deg]")
        axes[1, 0].set_ylabel("true heading error [deg]")
        axes[2, 0].set_ylabel("|unintended X,Y| [N]")
        axes[0, 0].legend(fontsize=7)
        fig.suptitle(f"Time histories, {loss:.0%} loss (dotted: onset, fault-aware switch)")
        fig.tight_layout()
        fig.savefig(OUT / f"fig_closed_loop_traces_loss{int(loss*100)}.png", dpi=120)
        plt.close(fig)


if __name__ == "__main__":
    import sys
    tag = sys.argv[1] if len(sys.argv) > 1 else ""
    run(tag=tag)
    print((OUT / "closed_loop_summary.md").read_text())
