"""Thruster geometries for EXP-000 and their planar allocation matrices.

Planar wrench  tau = [X, Y, N]^T  (surge force N, sway force N, yaw moment N*m)
produced by thruster forces f (N):  tau = B @ diag(a) @ f

Column of thruster i at position (x_i, y_i) with unit direction (dx_i, dy_i):
    B[:, i] = [dx_i, dy_i, x_i*dy_i - y_i*dx_i]
The third entry is the z-component of r x d (BODY z is DOWN, so positive N
turns the nose to starboard).

`constrained` lists the rows the allocator must hold at zero (priority axes).
`ctrl_rows` lists the rows the allocator controls (constrained + yaw).
"""
from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

X, Y, N = 0, 1, 2
ROOT = Path(__file__).resolve().parents[1]


def load_params(path: Path | None = None) -> dict:
    raw = json.loads((path or ROOT / "params_exp000.json").read_text())
    out = {}
    for group, items in raw.items():
        if group.startswith("_"):
            continue
        if "value" in items:  # top-level scalar/list entry
            out[group] = items["value"]
            continue
        for k, v in items.items():
            out[k] = v["value"]
    return out


def column(x: float, y: float, dx: float, dy: float) -> np.ndarray:
    return np.array([dx, dy, x * dy - y * dx])


@dataclass
class Geometry:
    name: str
    label: str
    thrusters: list[str]
    B: np.ndarray                      # 3 x n planar allocation matrix (healthy)
    constrained: list[int]             # rows forced to zero by the allocator
    lb: np.ndarray                     # per-thruster lower force bound (N, negative)
    ub: np.ndarray                     # per-thruster upper force bound (N)
    suspect: int = 0                   # index of the declared named suspect thruster
    notes: str = ""
    positions: list[tuple] = field(default_factory=list)
    directions: list[tuple] = field(default_factory=list)

    @property
    def n(self) -> int:
        return self.B.shape[1]

    @property
    def ctrl_rows(self) -> list[int]:
        return sorted(set(self.constrained) | {N})


def build_geometries(p: dict) -> dict[str, Geometry]:
    lb, ub = -p["f_max_rev"], p["f_max_fwd"]
    l = p["G12_half_width"]

    # G1/G2: two forward-pointing thrusters at y = -l (port) and y = +l (starboard).
    pos12 = [(0.0, -l), (0.0, +l)]
    dir12 = [(1.0, 0.0), (1.0, 0.0)]
    B12 = np.column_stack([column(*r, *d) for r, d in zip(pos12, dir12)])

    g1 = Geometry("G1", "2 parallel, yaw only, surge free", ["port", "stbd"], B12.copy(),
                  constrained=[], lb=np.full(2, lb), ub=np.full(2, ub), suspect=0,
                  notes="Surge is produced but neither controlled nor constrained.",
                  positions=pos12, directions=dir12)
    g2 = Geometry("G2", "2 parallel, yaw + zero-surge constraint", ["port", "stbd"], B12.copy(),
                  constrained=[X], lb=np.full(2, lb), ub=np.full(2, ub), suspect=0,
                  notes="Allocator holds net surge force at zero with priority over yaw.",
                  positions=pos12, directions=dir12)

    # G3: X-layout vectored thrusters. Front pair toe-in, rear pair toe-out, so every
    # line of action has the same moment arm (a+b)/sqrt(2) about the origin.
    a, b = p["G3_x_offset"], p["G3_y_offset"]
    th = np.deg2rad(p["G3_angle"])
    c, s = float(np.cos(th)), float(np.sin(th))
    pos3 = [(+a, -b), (+a, +b), (-a, -b), (-a, +b)]          # FP, FS, RP, RS
    dir3 = [(c, +s), (c, -s), (c, -s), (c, +s)]
    B3 = np.column_stack([column(*r, *d) for r, d in zip(pos3, dir3)])
    g3 = Geometry("G3", "4 vectored, planar 3-DOF (surge, sway, yaw)",
                  ["front_port", "front_stbd", "rear_port", "rear_stbd"], B3,
                  constrained=[X, Y], lb=np.full(4, lb), ub=np.full(4, ub), suspect=0,
                  notes="Allocator holds net surge and sway forces at zero with priority over yaw.",
                  positions=pos3, directions=dir3)
    return {"G1": g1, "G2": g2, "G3": g3}


def scaled_rows(g: Geometry, rows: list[int], L_ref: float, a: np.ndarray | None = None) -> np.ndarray:
    """Selected rows of B*diag(a) with the moment row divided by L_ref (all rows in N).

    Rank does not depend on scaling, but singular values and the condition number
    do: mixing N and N*m in one matrix makes cond() depend on the unit choice.
    """
    Ba = g.B * (np.ones(g.n) if a is None else a)
    S = np.diag([1.0, 1.0, 1.0 / L_ref])
    return (S @ Ba)[rows, :]


def null_space(M: np.ndarray, tol: float = 1e-9) -> np.ndarray:
    _, s, vt = np.linalg.svd(M)
    rank = int((s > tol).sum())
    return vt[rank:].T
