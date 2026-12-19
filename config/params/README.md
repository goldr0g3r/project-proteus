# config/params: the single parameter source

Every number the plant, controller, allocator, A2, predictor or estimators use comes from here (AGENTS.md §3). v0 is for the G2 design vehicle (D-014). **Every value is `assumed` or `calculated`**, carried unchanged from EXP-000, until a real vehicle is measured.

| file | role | who may read it |
|---|---|---|
| `plant_truth_g2.json` | `plant_truth`: what the simulated vehicle really is | the plant and the offline evaluator **only** |
| `nominal_g2.json` | `nominal`: what online code believes, plus design choices (gains, timing, allocator, dither, estimator) | online code |
| `sim_g2.json` | `simulation`: integration step and run length | the scenario runner |

Scenario quantities (hidden thruster loss, gyro bias, external yaw moment, seeds) are **not** parameters of the vehicle. They will go in `config/scenarios/`.

## Why truth and nominal are two files with equal values
- **Intuition.** A real controller never knows the true inertia; it uses its designer's belief. If the simulation lets the controller read the plant's own numbers, every model error disappears and the result looks better than it can be.
- **Example.** Suppose a scenario makes the true J_eff 0.42 kg·m² (20 % heavier) while nominal stays 0.35. The healthy predictor then mispredicts by a known, honest amount. Had the predictor read the truth file, it would be perfect and the diagnosis artificially easy.
- **Rule.** In v0 the two files hold equal values. Mismatch is created per scenario. Never edit nominal to match truth, or the reverse.
- **Enforced by:**
  - `_meta.role` in every file;
  - loaders that refuse the wrong role (Python `load_nominal` / `load_truth`, MATLAB `load_proteus_params(stem, role)`);
  - a test that fails if `firmware/`, `ml/` or `simulation/online/` mentions the truth file.

## Leaf format
`{"value", "unit" (SI only: rad not deg), "provenance" ∈ {measured, manufacturer, calculated, assumed, estimated}, "source", "range"}`. The validator rejects:
- missing keys;
- non-SI units such as `deg`;
- an unknown provenance;
- a value outside its range.

## Calculated values
The gains follow from the nominal model by pole placement, as derived in `experiments/EXP-000-geometry-feasibility/DERIVATIONS.md`:
- Kp = J·ω_n² = 0.35 × 4² = 5.6 N·m/rad
- Kd = 2ζω_n·J − D₁ = 2 × 0.8 × 4 × 0.35 − 0.5 = 1.74 N·m·s/rad
- Ki = Kp·(0.2·ω_n) = 5.6 × 0.8 = 4.48 N·m/(rad·s)

If you change J_eff, D1, ω_n, ζ or `integral_ratio`, recompute all three gains. `test_calculated_gains_match_their_formulas` fails until you do.

## Checks
```bash
.venv/bin/python -m pytest -q tests/params
```
```bash
matlab -batch "run('tools/params/check_load_proteus_params.m')"
```
Set up `.venv` once with `uv venv .venv && uv pip install --python .venv/bin/python -r requirements-dev.txt`.
