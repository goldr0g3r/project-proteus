"""Static allocation feasibility (no dynamics): items 1-11 of the EXP-000 brief.

Outputs (results/):
  static_matrices.md      allocation matrices, rank, singular values, null space
  static_fault_table.csv  one row per geometry x loss x yaw sign
  static_summary.md       condensed tables used in README
  fig_authority_vs_loss.png, fig_unintended_force.png, fig_g3_wrench_slice.png
"""
from __future__ import annotations

import csv
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

from allocation import YawLUT, allocate, wrench_slice, yaw_envelope
from geometry import N, X, Y, build_geometries, load_params, null_space, scaled_rows

OUT = Path(__file__).resolve().parents[1] / "results"
REQ_FRAC = 0.5          # reference yaw requirement as fraction of healthy constrained authority
CONSTRAINT_TOL = 0.5    # N; |X|,|Y| below this counts as "constraint respected"


def fmt(M):
    return "\n".join("    [" + ", ".join(f"{v:+.3f}" for v in row) + "]" for row in M)


def matrices_report(G, p):
    lines = ["# Allocation matrices, rank and conditioning (generated)\n",
             f"Moment row scaled by 1/L_ref, L_ref = {p['L_ref']} m, so every row is in N. "
             "Rank does not depend on this choice; singular values and condition number do.\n"]
    for g in G.values():
        rows = g.ctrl_rows
        M = scaled_rows(g, rows, p["L_ref"])
        s = np.linalg.svd(M, compute_uv=False)
        ns = null_space(M)
        lines += [f"## {g.name}: {g.label}\n",
                  f"Thrusters: {', '.join(f'{t} at (x,y)={pos}, d={tuple(round(v,3) for v in d)}' for t, pos, d in zip(g.thrusters, g.positions, g.directions))}\n",
                  "Full planar B (rows X [N], Y [N], N [N*m]; columns = thrusters, per newton of thrust):\n",
                  "```\n" + fmt(g.B) + "\n```\n",
                  f"Controlled/constrained rows: {['XYN'[r] for r in rows]}  ->  "
                  f"rank {np.linalg.matrix_rank(M)} of {len(rows)} rows, n = {g.n} thrusters, "
                  f"redundancy n - rank = {g.n - np.linalg.matrix_rank(M)}\n",
                  f"Singular values (N per N): {np.round(s, 4).tolist()}, condition number {s[0]/s[-1]:.3f}\n",
                  "Null space basis (thrust patterns that produce no controlled wrench): "
                  + ("none" if ns.size == 0 else str(np.round(ns.T, 3).tolist())) + "\n",
                  f"Note: {g.notes}\n"]
    (OUT / "static_matrices.md").write_text("\n".join(lines))


def nominal_reach(g, a, p, lut, n_req):
    """Nominal (a_hat = 1) allocator driven by any yaw demand N_d (e.g. by an integrator).

    Returns max achieved yaw in the direction of n_req, wrench there, and the wrench at
    the smallest demand that achieves n_req (None if unreachable)."""
    Ba = g.B * a
    actual = Ba @ lut.table.T                      # 3 x grid
    sgn = np.sign(n_req)
    yaw = sgn * actual[N]
    i_best = int(np.argmax(yaw))
    reach = np.where(yaw >= abs(n_req) - 1e-9)[0]
    at_req = None
    if reach.size:
        i = reach[np.argmin(np.abs(lut.grid[reach]))]
        at_req = (lut.grid[i], actual[:, i], lut.table[i])
    # best yaw while unintended forces stay within tolerance (constrained rows only)
    ok = np.ones(actual.shape[1], bool)
    for r in g.constrained:
        ok &= np.abs(actual[r]) <= CONSTRAINT_TOL
    best_ok = float(np.max(yaw[ok])) if ok.any() else 0.0
    return actual[:, i_best], at_req, best_ok


def run():
    OUT.mkdir(exist_ok=True)
    p = load_params()
    G = build_geometries(p)
    matrices_report(G, p)
    losses = p["loss_levels"]
    rows = []
    curves = {}
    for g in G.values():
        healthy = yaw_envelope(g, np.ones(g.n))
        n_max = 3 * max(abs(healthy[0]), healthy[1], 1.0)
        lut_nom = YawLUT(g, np.ones(g.n), p["L_ref"], p["w_constraint"], n_max)
        for loss in losses:
            a = np.ones(g.n)
            a[g.suspect] = 1 - loss
            M = scaled_rows(g, g.ctrl_rows, p["L_ref"], a)
            s = np.linalg.svd(M, compute_uv=False)
            rank = int(np.linalg.matrix_rank(M, tol=1e-9))
            env = yaw_envelope(g, a)
            env_relaxed = yaw_envelope(g, a, constrained=[])
            for sgn, idx in ((+1, 1), (-1, 0)):
                n_req = sgn * REQ_FRAC * abs(healthy[idx])
                best, at_req, best_ok = nominal_reach(g, a, p, lut_nom, n_req)
                fa_feasible = abs(n_req) <= abs(env[idx]) + 1e-9
                f_fa = allocate(g, np.array([0, 0, n_req]), a, p["L_ref"], p["w_constraint"])
                w_fa = (g.B * a) @ f_fa
                sat_fa = "".join("+" if f >= u - 1e-6 else "-" if f <= l + 1e-6 else "." for f, l, u in zip(f_fa, g.lb, g.ub))
                rows.append(dict(
                    geometry=g.name, loss=loss, a=1 - loss, sign=sgn,
                    rank_ctrl=rank, sigma_min=s[-1] if rank == len(g.ctrl_rows) else 0.0,
                    cond=(s[0] / s[-1]) if rank == len(g.ctrl_rows) else np.inf,
                    healthy_env=abs(healthy[idx]),
                    fa_env=abs(env[idx]), fa_env_frac=abs(env[idx]) / abs(healthy[idx]),
                    relaxed_env=abs(env_relaxed[idx]),
                    nom_max_yaw=sgn * best[N], nom_max_X=best[X], nom_max_Y=best[Y],
                    nom_max_yaw_constraint_ok=best_ok,
                    n_req=n_req,
                    nom_reaches_req=at_req is not None,
                    nom_demand_needed=at_req[0] if at_req else np.nan,
                    nom_X_at_req=at_req[1][X] if at_req else np.nan,
                    nom_Y_at_req=at_req[1][Y] if at_req else np.nan,
                    fa_feasible=fa_feasible,
                    fa_yaw_at_req=w_fa[N], fa_X_at_req=w_fa[X], fa_Y_at_req=w_fa[Y],
                    fa_saturation=sat_fa,
                ))
            if loss in (0.0, 0.5, 1.0):
                curves[(g.name, loss)] = ((g.B * a) @ lut_nom.table.T, lut_nom.grid)

    with open(OUT / "static_fault_table.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=list(rows[0]))
        w.writeheader()
        for r in rows:
            w.writerow({k: (f"{v:.4f}" if isinstance(v, float) else v) for k, v in r.items()})

    summary(rows)
    plots(G, p, rows, curves)
    return rows


def summary(rows):
    L = ["# Static feasibility summary (generated by src/static_analysis.py)\n",
         f"Reference requirement N_req = {REQ_FRAC:.0%} of the healthy constrained yaw authority, per sign. "
         "'FA' = fault-aware allocator with exact a (oracle, best case). 'NOM' = nominal allocator (a_hat = 1) "
         "driven by whatever demand the feedback loop asks for.\n",
         "| Geo | loss | sign | rank | cond | FA max yaw [N·m] (% healthy) | NOM max yaw [N·m] | NOM max yaw with |X|,|Y|≤0.5 N | "
         "N_req [N·m] | NOM reaches? demand needed | NOM unintended X, Y at N_req [N] | FA feasible? | FA saturation |",
         "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
    for r in rows:
        L.append(
            f"| {r['geometry']} | {r['loss']:.0%} | {'+' if r['sign']>0 else '−'} | {r['rank_ctrl']} | "
            f"{r['cond']:.2f} | {r['fa_env']:.2f} ({r['fa_env_frac']:.0%}) | {r['nom_max_yaw']:.2f} | "
            f"{r['nom_max_yaw_constraint_ok']:.2f} | {r['n_req']:+.2f} | "
            f"{'yes, ' + format(r['nom_demand_needed'], '+.2f') if r['nom_reaches_req'] else 'no'} | "
            + (f"{r['nom_X_at_req']:+.2f}, {r['nom_Y_at_req']:+.2f}" if r['nom_reaches_req'] else "—")
            + f" | {'yes' if r['fa_feasible'] else 'NO'} | `{r['fa_saturation']}` |")
    (OUT / "static_summary.md").write_text("\n".join(L) + "\n")


def plots(G, p, rows, curves):
    fig, axes = plt.subplots(1, 3, figsize=(15, 4.3), sharey=True)
    for ax, g in zip(axes, G.values()):
        for sgn, ls in ((+1, "-"), (-1, "--")):
            rr = [r for r in rows if r["geometry"] == g.name and r["sign"] == sgn]
            loss = [r["loss"] * 100 for r in rr]
            ax.plot(loss, [r["fa_env"] / r["healthy_env"] for r in rr], "o" + ls, c="C0",
                    label=f"fault-aware envelope ({'+' if sgn>0 else '−'}N)")
            ax.plot(loss, [abs(r["nom_max_yaw"]) / r["healthy_env"] for r in rr], "s" + ls, c="C3", mfc="none",
                    label=f"nominal alloc., any demand ({'+' if sgn>0 else '−'}N)")
            ax.plot(loss, [r["nom_max_yaw_constraint_ok"] / r["healthy_env"] for r in rr], "^" + ls, c="C2",
                    mfc="none", label=f"nominal, constraint kept ({'+' if sgn>0 else '−'}N)")
        ax.axhline(REQ_FRAC, c="gray", lw=0.8)
        ax.set_title(f"{g.name}: {g.label}", fontsize=9)
        ax.set_xlabel("effectiveness loss on suspect thruster [%]")
        ax.grid(alpha=0.3)
    axes[0].set_ylabel("max yaw moment / healthy max  [-]")
    axes[0].legend(fontsize=7, loc="lower left")
    fig.suptitle("Static yaw authority vs loss (gray line = reference requirement)")
    fig.tight_layout()
    fig.savefig(OUT / "fig_authority_vs_loss.png", dpi=130)
    plt.close(fig)

    fig, axes = plt.subplots(1, 3, figsize=(15, 4.3))
    for ax, g in zip(axes, G.values()):
        for loss, c in ((0.0, "k"), (0.5, "C1"), (1.0, "C3")):
            if (g.name, loss) not in curves:
                continue
            w, _ = curves[(g.name, loss)]
            ax.plot(w[N], w[X], c=c, label=f"X, loss {loss:.0%}")
            if g.name == "G3":
                ax.plot(w[N], w[Y], c=c, ls="--", label=f"Y, loss {loss:.0%}")
        ax.set_xlabel("achieved yaw moment N [N·m]")
        ax.set_ylabel("unintended force [N]")
        ax.set_title(f"{g.name}: nominal allocator, faulted plant", fontsize=9)
        ax.grid(alpha=0.3)
        ax.legend(fontsize=7)
    fig.suptitle("Unintended surge (X) and sway (Y) when the nominal allocator is used on a faulted thruster")
    fig.tight_layout()
    fig.savefig(OUT / "fig_unintended_force.png", dpi=130)
    plt.close(fig)

    g = G["G3"]
    fig, ax = plt.subplots(figsize=(6, 5))
    for loss, c in ((0.0, "k"), (0.3, "C0"), (0.5, "C1"), (1.0, "C3")):
        a = np.ones(4)
        a[g.suspect] = 1 - loss
        pts = wrench_slice(g, a, free_row=Y, fixed_row=X)
        pts = np.vstack([pts, pts[:1]])
        ax.plot(pts[:, 0], pts[:, 1], c=c, label=f"loss {loss:.0%} on {g.thrusters[g.suspect]}")
    ax.axvline(0, c="gray", lw=0.8)
    ax.set_xlabel("sway force Y [N]")
    ax.set_ylabel("yaw moment N [N·m]")
    ax.set_title("G3 attainable (Y, N) with X = 0\n(vertical gray line: the Y = 0 constraint)", fontsize=9)
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8)
    fig.tight_layout()
    fig.savefig(OUT / "fig_g3_wrench_slice.png", dpi=130)
    plt.close(fig)


if __name__ == "__main__":
    run()
    print((OUT / "static_summary.md").read_text())
