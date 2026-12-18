"""Allocators and authority envelopes.

Allocator (both nominal and fault-aware use the SAME algorithm; only the
effectiveness belief a_hat differs):

    minimise  || W (B_hat f - tau_d) ||^2 + lam ||f||^2     s.t.  lb <= f <= ub
    B_hat = B diag(a_hat)

W puts weight w_c on constrained rows (surge/sway held at 0), 1 on the yaw row
(scaled by 1/L_ref so every row is in newtons), and 0 on rows that are free.
Nominal allocation:     a_hat = 1 (fault-unaware).
Fault-aware allocation: a_hat = believed effectiveness of the suspect.

Envelope (static authority): linear programme
    max / min  (B diag(a) f)_N   s.t.  (B diag(a) f)_c = 0 for constrained rows c,  lb <= f <= ub
which is the best ANY allocator could do with perfect knowledge of a.
"""
from __future__ import annotations

import numpy as np
from scipy.optimize import linprog, lsq_linear

from geometry import N, Geometry


def weights(g: Geometry, L_ref: float, w_c: float, constrained: list[int] | None = None) -> np.ndarray:
    cons = g.constrained if constrained is None else constrained
    w = np.zeros(3)
    w[N] = 1.0 / L_ref
    for r in cons:
        w[r] = w_c
    return w


def allocate(g: Geometry, tau_d: np.ndarray, a_hat: np.ndarray, L_ref: float, w_c: float,
             lam: float = 1e-6, constrained: list[int] | None = None) -> np.ndarray:
    w = weights(g, L_ref, w_c, constrained)
    Bh = g.B * a_hat
    A = np.vstack([w[:, None] * Bh, np.sqrt(lam) * np.eye(g.n)])
    rhs = np.concatenate([w * tau_d, np.zeros(g.n)])
    res = lsq_linear(A, rhs, bounds=(g.lb, g.ub), method="bvls", tol=1e-12)
    return res.x


def yaw_envelope(g: Geometry, a: np.ndarray, constrained: list[int] | None = None) -> tuple[float, float]:
    """(N_min, N_max) in N*m reachable with constrained rows exactly zero."""
    cons = g.constrained if constrained is None else constrained
    Ba = g.B * a
    A_eq = Ba[cons, :] if cons else None
    b_eq = np.zeros(len(cons)) if cons else None
    bounds = list(zip(g.lb, g.ub))
    out = []
    for sgn in (+1.0, -1.0):
        r = linprog(-sgn * Ba[N], A_eq=A_eq, b_eq=b_eq, bounds=bounds, method="highs")
        out.append(sgn * -r.fun if r.status == 0 else 0.0)
    return min(out[1], 0.0), max(out[0], 0.0)


def wrench_slice(g: Geometry, a: np.ndarray, free_row: int, fixed_row: int, n_dir: int = 180):
    """Boundary of the attainable set in the (free_row, N) plane with fixed_row = 0."""
    Ba = g.B * a
    pts = []
    for th in np.linspace(0, 2 * np.pi, n_dir, endpoint=False):
        c = np.zeros(3)
        c[free_row], c[N] = np.cos(th), np.sin(th)
        r = linprog(-(c @ Ba), A_eq=Ba[[fixed_row], :], b_eq=[0.0],
                    bounds=list(zip(g.lb, g.ub)), method="highs")
        if r.status == 0:
            w = Ba @ r.x
            pts.append((w[free_row], w[N]))
    return np.array(pts)


class YawLUT:
    """Allocation for yaw-only demand tau_d = [0, 0, N_d] tabulated over N_d.

    With lam > 0 the bounded least-squares solution is unique and piecewise
    linear in N_d, so linear interpolation of a fine table reproduces it
    (checked in tests). This is also a plausible embedded implementation.
    """

    def __init__(self, g: Geometry, a_hat: np.ndarray, L_ref: float, w_c: float,
                 n_max: float, n_pts: int = 1601, constrained: list[int] | None = None):
        self.grid = np.linspace(-n_max, n_max, n_pts)
        self.table = np.array([allocate(g, np.array([0.0, 0.0, nd]), a_hat, L_ref, w_c,
                                        constrained=constrained) for nd in self.grid])
        self.believed = (g.B * a_hat) @ self.table.T  # 3 x n_pts, wrench the allocator believes

    def __call__(self, n_d: float) -> np.ndarray:
        n_d = float(np.clip(n_d, self.grid[0], self.grid[-1]))
        return np.array([np.interp(n_d, self.grid, self.table[:, i]) for i in range(self.table.shape[1])])

    def believed_yaw(self, n_d: float) -> float:
        n_d = float(np.clip(n_d, self.grid[0], self.grid[-1]))
        return float(np.interp(n_d, self.grid, self.believed[N]))
