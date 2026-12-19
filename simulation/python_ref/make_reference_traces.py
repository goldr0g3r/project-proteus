"""Regenerate tests/plant/reference/*.csv from the Python reference plant.

Run from the repo root:  .venv/bin/python simulation/python_ref/make_reference_traces.py
The CSVs are the expected outputs the Simulink harness compares against.
"""
import csv
import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(Path(__file__).resolve().parent))
import g2_plant  # noqa: E402

OUT = ROOT / "tests" / "plant" / "reference"
COLS = ["t", "u_port_cmd", "u_stbd_cmd", "a_port", "a_stbd", "tau_ext",
        *g2_plant.STATE, "fe_port", "fe_stbd"]


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main() -> None:
    OUT.mkdir(parents=True, exist_ok=True)
    scen_path = ROOT / "tests" / "plant" / "scenarios_g2.json"
    scen = json.loads(scen_path.read_text())["scenarios"]
    p = g2_plant.plant_from_truth()
    dt = g2_plant.pp.load_sim("g2")["simulation.dt"]
    files = {}
    for name, sc in scen.items():
        rows = g2_plant.simulate(sc, p, dt)
        path = OUT / f"{name}.csv"
        with path.open("w", newline="") as fh:
            w = csv.writer(fh)
            w.writerow(COLS)
            for r in rows:
                w.writerow([f"{r[c]:.12g}" for c in COLS])
        files[path.name] = sha(path)
    manifest = {
        "generator": "simulation/python_ref/make_reference_traces.py",
        "origin": "simulated (Python reference plant, assumed parameters)",
        "dt_s": dt, "integrator": "fixed-step RK4, zero-order-hold inputs",
        "params_sha256": {f: sha(ROOT / "config" / "params" / f) for f in ("plant_truth_g2.json", "sim_g2.json")},
        "scenarios_sha256": sha(scen_path),
        "files_sha256": files,
    }
    (OUT / "manifest.json").write_text(json.dumps(manifest, indent=2) + "\n")
    print(f"wrote {len(files)} traces to {OUT.relative_to(ROOT)}")


if __name__ == "__main__":
    main()
