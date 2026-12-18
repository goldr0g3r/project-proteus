"""Regenerate every EXP-000 result from params_exp000.json.

    cd experiments/EXP-000-geometry-feasibility
    uv venv .venv --python 3.14 && uv pip install --python .venv/bin/python -r requirements.txt
    .venv/bin/python -m pytest -q tests
    .venv/bin/python src/run_all.py          # ~15 min on a Ryzen 7 4800H (closed-loop sweeps dominate)

Writes results/ and results/run_manifest.json (parameter-file SHA-256, package versions, timings).
"""
from __future__ import annotations

import hashlib
import json
import platform
import sys
import time
from importlib.metadata import version
from pathlib import Path

import closed_loop
import observability
import sensing
import static_analysis

ROOT = Path(__file__).resolve().parents[1]


def render_params():
    raw = json.loads((ROOT / "params_exp000.json").read_text())
    L = ["# EXP-000 parameter table (generated from params_exp000.json by src/run_all.py)\n",
         raw["_meta"]["purpose"] + "\n",
         "| group | name | value | unit | provenance | source / justification | plausible range |",
         "|---|---|---|---|---|---|---|"]
    for grp, items in raw.items():
        if grp.startswith("_"):
            continue
        entries = {grp: items} if "value" in items else items
        for name, v in entries.items():
            L.append(f"| {grp} | {name} | {v['value']} | {v['unit']} | {v['provenance']} | {v['source']} | {v['range']} |")
    (ROOT / "results" / "parameters_table.md").write_text("\n".join(L) + "\n")


def main():
    t0 = time.time()
    timings = {}
    render_params()
    for name, fn in (("static_analysis", static_analysis.run),
                     ("observability", observability.run),
                     ("sensing", sensing.run),
                     ("closed_loop", lambda: closed_loop.run(tag="")),
                     ("closed_loop_wn2", lambda: closed_loop.run(tag="_wn2"))):
        t = time.time()
        fn()
        timings[name] = round(time.time() - t, 1)
        print(f"{name}: {timings[name]} s", flush=True)
    params = (ROOT / "params_exp000.json").read_bytes()
    manifest = dict(
        experiment="EXP-000-geometry-feasibility",
        params_file="params_exp000.json",
        params_sha256=hashlib.sha256(params).hexdigest(),
        python=sys.version.split()[0], platform=platform.platform(),
        packages={p: version(p) for p in ("numpy", "scipy", "matplotlib")},
        timings_s=timings, total_s=round(time.time() - t0, 1),
        origin="simulated (reference model, assumed parameters); no measured data",
    )
    (ROOT / "results" / "run_manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")


if __name__ == "__main__":
    main()
