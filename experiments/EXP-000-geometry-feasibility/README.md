# EXP-000: geometry and sensing feasibility (mathematical and numerical)

Status: **simulation-only feasibility study, assumed parameters, not reviewed.** Nothing here is a dissertation result. The geometry is **not frozen**: this folder gives the evidence and a recommendation for Anandhu's decision.
Date 2026-12-17 · author Claude Code · origin: simulated (Python reference model), no measured data.

## 1. Question

Before freezing vehicle geometry or building the authoritative Simulink plant:

1. Which thruster configuration makes the B5 + A2 research question meaningful? Meaningful here means a missed reallocation **and** a wrong reallocation both have a measurable cost.
2. Does a conventional feedback controller with nominal allocation already recover as well as fault-aware allocation?
3. Which heading-sensing configuration lets B5 distinguish gyro bias and lets the controller keep a trustworthy heading?

Configurations:
- **G1:** 2 parallel thrusters, yaw only, surge free.
- **G2:** same hardware, yaw plus a zero-net-surge requirement (turn in place).
- **G3:** 4 vectored thrusters, planar 3-DOF.
- **G4:** Nereid's actual geometry.
- **S1:** gyro only.
- **S2:** gyro + camera-only yaw rate.
- **S3:** gyro + target-referenced camera heading.

**G4 is not evaluated.** Nereid at commit `722f11f` (2026-10-25) documents the allocation *method* (`docs/controls/thruster_allocation.md`) but no thruster count, positions or directions. `hardware/mechanical/cad/`, `config/vehicle/` and `models/*/parameters/` contain only `.gitkeep`. No verified geometry exists to analyse. G4 becomes evaluable once Nereid's layout is measured or drawn: add it to `src/geometry.py` and rerun.

## 2. Reproduce

```bash
cd experiments/EXP-000-geometry-feasibility
```

```bash
uv venv .venv --python 3.14 && uv pip install --python .venv/bin/python -r requirements.txt
```

```bash
.venv/bin/python -m pytest -q tests
```

```bash
.venv/bin/python src/run_all.py
```

`run_all.py` regenerates everything in `results/` and writes `results/run_manifest.json` (parameter-file SHA-256, package versions, timings). Parameters: `params_exp000.json`, rendered as `results/parameters_table.md`. These are experiment-local placeholders, deliberately **not** `config/params/`: nothing production-grade should load them.

| file | content |
|---|---|
| `DERIVATIONS.md` | the maths, explained for the viva (intuition → example → equation → implementation → test) |
| `src/geometry.py`, `src/allocation.py` | B matrices, bounded least-squares allocator, LP authority envelope |
| `src/static_analysis.py` | items 1–11 static: rank, conditioning, envelopes, loss sweep, unintended forces |
| `src/dynamics.py`, `src/closed_loop.py` | smallest reference model + PID; closed-loop arms; gain sensitivity |
| `src/observability.py` | identifiability, ML feature redundancy, null-space dither |
| `src/sensing.py` | S1/S2/S3 heading estimation under bias, dropout, delay, validity |
| `tests/` | 23 checks aimed at the likely mistakes (signs, units, closed forms, causality, step size, outage handling) |

## 3. What was run (evidence words per AGENTS.md)

| command | observed |
|---|---|
| `.venv/bin/python -m pytest -q tests` | **23 passed** |
| `.venv/bin/python src/run_all.py` | completed; outputs in `results/`, manifest in `results/run_manifest.json` |

Everything below is **simulation with assumed parameters**: a decoupled planar reference model, ideal yaw sensing in the allocation study, a synthetic camera in the sensing study, and an oracle effectiveness in `FA-oracle`. No Simulink, SIL, PIL, bench or in-water evidence exists.

Two bugs were found and fixed during the work, and both are worth knowing:
1. **Control rate versus diagnostic rate.** A 50 Hz control rate with a 20 Hz diagnostic produced 25 Hz windows, because `round(2.5) == 2`. Fixed with f_ctrl = 100 Hz plus an assertion.
2. **Missing bumpless transfer.** The integrator over-drove the vehicle when the allocator switched, adding a −17° overshoot that penalised the fault-aware arm. Fixed with bumpless integrator re-initialisation (DERIVATIONS §7), applied to every switching arm.

## 4. Results by requested item

Tables: `results/static_matrices.md`, `results/static_summary.md`, `results/closed_loop_summary.md`, `results/gain_sensitivity_wn2/closed_loop_summary.md`, `results/observability_summary.md` and `results/sensing_summary.md`.

| # | item | G1 | G2 | G3 |
|---|---|---|---|---|
| 1 | geometry & frames | port/stbd at y = ∓0.2 m, both forward; BODY x-fwd y-stbd z-down | same hardware as G1 | X-layout at (±0.2, ±0.15) m, 45°; equal arms 0.247 m |
| 2 | allocation matrix | `[[1,1],[0,0],[.2,−.2]]` | same | 3 × 4 (DERIVATIONS §2) |
| 3 | rank / cond (moment row ÷ 0.2 m) | rank 1 (N only), cond 1.0 | rank 2, cond 1.0 | rank 3, cond 1.75 |
| 4 | nominal redundancy | 1 (pure surge; "free" only because surge is ignored) | **0** | 1 (front-vs-rear squeeze) |
| 5 | post-fault rank / authority at 100 % loss | rank 1 kept; 43 % (+N), 57 % (−N) | **rank 2 → 1, 0 % yaw while X = 0 is held** | rank 3 kept; 50 % both signs |
| 6 | max yaw, healthy | ±14.0 N·m | ±12.0 N·m | ±29.7 N·m |
| 7 | yaw with surge/sway constraints | n/a | 12.0 → 8.0/6.0 (50 % loss) | 29.7 → 24.8/22.3 (50 % loss) |
| 8 | loss sweep 10–100 % | monotone; nominal = fault-aware envelope at every loss | fault-aware envelope falls to 0 | falls to 50 % |
| 9 | ± saturation | asymmetric limits (40 N fwd / 30 N rev) make ±N differ, e.g. G2 at 10 % loss: +N unchanged (reverse limit binds), −N −10 % | | |
| 10 | unintended force, nominal allocator at 50 % of healthy authority | 11.7 N surge at 50 % loss, **ignored by design** | 10.0 N surge at 50 % loss | 6.1 N surge **and** 6.1 N sway at 50 % loss |
| 11 | nominal vs fault-aware | **identical static authority**; FA only redistributes effort and *increases* surge | FA removes surge; nominal reaches yaw only by violating X = 0 | FA removes surge/sway; nominal reaches yaw only by violating X = Y = 0 |
| 12 | bounded graceful degradation | yaw kept; surge unbounded | needs an explicit A2 mode that releases the surge constraint at high loss (FA-relax) | strict constraints at zero margin lose heading; same A2 priority decision |
| 13 | identifiability | passive: which-thruster not identifiable; loss-vs-load only in maneuver windows. **Common-mode dither: unique** (sign); medians separate >30×, but 8/42 healthy *maneuver* windows exceed a 0.02 rad/s threshold, so a maneuver gate is needed | same as G1; dither costs ≈ ±4 cm zero-mean surge | passive: same. **Null-space dither: pairs only** {FP,RS} vs {FS,RP} |
| 14 | ML features | 40 × 6; features 7 and 8 collinear (corr −1.000) | same | 40 × 8; same collinearity; interface change |
| 15 | STM32 compute (estimate) | closed form | closed form / 2-variable case split | bounded allocation by ≤81-case active set (≈10⁴ flops, deterministic bound) or LUT 25.6 kB per â |
| 16 | extra effort vs current plan (estimate) | 0 h | +6–10 h (surge state, constraint, scoring) | +25–40 h (3-DOF plant, 4-channel C allocator, interfaces, features, params) |

### Static versus dynamic, kept separate

- **Static** (`fig_authority_vs_loss.png`, `fig_unintended_force.png`, `fig_g3_wrench_slice.png`): what any allocator could reach with perfect knowledge, versus what the nominal allocator reaches when a feedback loop drives it.
- **Dynamic** (`fig_closed_loop_vs_loss.png`, `fig_closed_loop_traces_loss50.png`, `fig_closed_loop_traces_loss100.png`): what the vehicle actually does in a hold → turn → reversal maneuver with fault onset at 15 s and the reallocation switch at 17 s.

### The central dynamic question: is conventional feedback already enough?

| | stiff PID, ω_n = 4 rad/s | soft PID, ω_n = 2 rad/s (sensitivity) |
|---|---|---|
| heading RMSE gap, NOM-PID − FA-oracle (feasible cases, n = 58) | small: median 0.3–0.7° per geometry, max 2.7° | larger: median 0.8–1.9°, max 9.1° (G1 at 100 % loss, 25 % load: 31.3° → 22.2°) |
| first peak after onset | identical in all arms (occurs before the switch) | identical |
| unintended translation, G2/G3 (loss ≥ 30 %, feasible) | FA ≈ 5× less force, ≈ 10× less drift (medians 4.7×, 10.5×) | same (5.1×, 11.4×) |
| unintended translation, G1 | FA worse in 20 of 20 feasible cases | FA worse in 19 of 20 |
| PD without integral action | cannot hold heading under load (72°+ steady error at 50 % load); not a fair baseline | |

**For heading, a well-tuned PID with nominal allocation is nearly equivalent to oracle fault-aware allocation.** Fault-aware allocation matters on axes that have **no feedback**: surge and sway, because there is no DVL or position fix. It also matters when the heading loop is soft. This was found with the baseline tuned seriously: PID with anti-windup, trimmed start, and the same gains in every arm.

**A wrong reallocation** (healthy vehicle, â = 0.5) costs almost nothing in heading; it even slightly *improves* RMSE through higher loop gain. In G2 and G3 it causes 10–21 m of drift at 25–75 % load, comparable to *missing* a 30–50 % fault. **A heading-only score cannot see wrong reallocations at all.**

**Without severity**, a 3-class diagnosis gives no â. A fixed â = 0.5 *worsens* unintended force for mild faults (G3, 10 % loss: 2.1 N vs 0.5 N rms).

### Sensing

| config | under 0.01 rad/s gyro bias (8 seeds) | consequence for B5 / A2 |
|---|---|---|
| S1 | heading error grows as b·t: **25.8°** after 45 s; bias invisible | GYRO_BIAS **not identifiable**: bias and constant load both give a constant residual |
| S2 aligned | bias estimated (0.0099 ± 0.002 rad/s); heading still drifts (≈ 2° by 60 s) | independent cross-check works; heading not bounded; with no bias it *adds* noise (1.8° vs 0.1°), so gate the update |
| S2 unaligned / delayed | false bias during turns up to **0.085 rad/s** at 0.3 s delay with **no bias present** | time alignment by capture time is mandatory (brief §6) |
| S3 target heading | bias 0.0100 ± 0.0001 rad/s; final heading error 0.05° | heading bounded **only while the target is in view** (\|ψ\| < 30° here); outage at the wrong moment: RMSE 2.8° → 9.2° |

## 5. Geometry selection decision matrix

Scores are 1 (poor) to 3 (good), and each cites evidence above. **The weights are my judgement, not data.** Change them and the totals change: the matrix makes the trade-off explicit, it does not decide it.

| criterion | weight | G1 | G2 | G3 | evidence |
|---|---|---|---|---|---|
| research question has stakes (missed **and** wrong reallocation measurably cost something) | 3 | 1 | 3 | 3 | §4 dynamic: G1 has no heading benefit with stiff PID, and its only cost is surge, which G1 ignores |
| tolerance to total loss | 1 | 2 | 1 | 3 | items 5, 12 |
| identifiability of the named thruster (with dither) | 2 | 3 | 3 | 2 | item 13 |
| continuity with current docs/interfaces (2 channels, 40 × 6, SR-PLT-01) | 2 | 3 | 3 | 1 | item 14 |
| implementation effort / schedule risk | 2 | 3 | 2 | 1 | item 16 |
| embedded complexity | 1 | 3 | 3 | 2 | item 15 |
| physical relevance (realistic mission requirement / common layout) | 1 | 1 | 2 | 3 | G1 lets the vehicle surge freely while turning; G3 is common on small commercial ROVs; Nereid unknown |
| **weighted total (max 36)** | | **27** | **31** | **25** | |

What would flip it:
- Nereid turns out to be vectored and the schedule has ~4 spare weeks: G3 becomes attractive.
- Translation is declared irrelevant to the mission: the research question collapses to G1 and loses its stakes.

## 6. Recommendation (for Anandhu's decision, not frozen)

**Minimum viable geometry: G2.** Two parallel horizontal thrusters, with a declared *turn-in-place* requirement: net surge held at zero by allocation priority.
- **Same hardware and channels as the current plan.** The 2-channel interfaces and the 40 × 6 feature window are unchanged. SR-PLT-01 gains one surge state.
- **Stakes on both sides.** It is the smallest change that gives both a missed fault and a wrong reallocation a measurable, unmeasured-axis cost (surge drift), which feedback cannot correct.
- **An explicit degraded mode.** At high loss, A2 has a real priority decision to make: a declared mode that releases the surge constraint in favour of yaw.
- **Identifiable with dither.** A zero-mean common-mode surge dither (±4 cm) separates port from starboard by sign.
- **G3 stays a declared extension**, not the primary experiment.

**Sensing: S2 + S3 on the bench, with roles kept separate.**
- The **camera-only yaw rate** (S2 signal) feeds B5's independent gyro cross-check, compared by capture time.
- The **target-referenced heading** (S3) feeds the heading estimator, with episodes kept inside target visibility or the outage limits reported.
- Gate bias updates on persistent disagreement.
- S1 alone cannot support a GYRO_BIAS class, so S1 should only appear as an ablation.

## 7. Decisions requested (proposed, not applied to DECISION_LOG or requirements)

| id | proposal | changes |
|---|---|---|
| P-1 | Primary geometry G2 (turn-in-place zero-surge requirement); G3 as an extension | A-01 → design vehicle; SR-PLT-01 adds surge state |
| P-2 | Baseline heading controller is PID with anti-windup and bumpless transfer, not PD | A-08 (the brief already allows integral action when load warrants it; the evidence shows it does) |
| P-3 | Recovery and wrong-action scoring includes **unintended translation** (surge impulse or drift), not heading alone | VERIFICATION_VALIDATION_PLAN §3, `config/scoring/` (freeze list) |
| P-4 | A2 needs a severity estimate (or a severity-independent policy) before fault-aware allocation; candidate: dither lock-in amplitude ∝ (1 − a) | SR-SUP-05 wording; new classical estimator |
| P-5 | Optional shared null-space/common-mode dither as active excitation, identical for all four policies | ConOps, A2 spec, feature spec (adds a candidate feature) |
| P-6 | Healthy predictor must be measurement-corrected; the open-loop version drifts to a false operating point under load | brief §5.3; B5 spec |
| P-7 | Sensing S2 + S3 with separated roles; S1 only as ablation | A-06, A-09 |
| P-8 | Explicit A2 degraded mode "yaw priority, surge constraint released" | ConOps §3 modes, SR-SUP |

## 8. Risks and unresolved assumptions

- **All parameters are assumed** (`results/parameters_table.md`). Conclusions are about *structure* (which axis has feedback, rank, collinearity), not numbers. Thrust limits, J, damping, lag and arms should be replaced by measured or manufacturer values before any reported result.
- **Simplified reference model:** decoupled planar dynamics, no Coriolis/Munk coupling, constant load, no current, ideal yaw sensing in the allocation study. Drift metres are indicative only.
- **FA-oracle uses the true a.** It is an upper bound on what reallocation can add, not a method.
- **Arbitrary thresholds, chosen without data:**
  - 2 s diagnosis delay;
  - 0.5 N constraint tolerance;
  - priority weight 1000;
  - 50 % reference requirement;
  - 0.5 Hz, 3 N dither.
- **Gain choice matters for the heading conclusion.** Stiff and soft PID give different answers. The final gains need a documented tuning rule and must be frozen before the comparison.
- **Dither acceptability.** Energy, noise and operator acceptance of a deliberate ±4 cm oscillation are not assessed. The lock-in test false-alarms in windows just after maneuvers (8/42 healthy windows at 0.02 rad/s); the maneuver gate is not designed or tested yet.
- **S3 visibility.** A single stationary target covers only ±30° of heading here. Either restrict maneuvers or use several targets.
- **The closed loop is deterministic** (no sensor noise; one exogenous history per case). The sensing study used 8 seeds.
- **Nereid geometry is unknown (G4).** The board part (C-04), MATLAB release (A-10) and academic deadlines remain open.

## 9. Proposed EXP-001: authoritative G2 plant and matched feasibility traces

**Precondition:** Anandhu accepts or changes P-1 … P-3.

1. **Parameter set v0** in `config/params/` (truth and nominal in separate files), seeded from `params_exp000.json` with provenance kept as *assumed*. Acceptance: SR-PLT-03 inspection; JSON loads in MATLAB (`jsondecode`) and Python.
2. **Simulink G2 plant** (Anandhu builds the `.slx`; Claude supplies the block specification and `.m` runner):
   - yaw + surge states;
   - actuators with lag, bounds and hidden a on the lagged force;
   - separate MeasBus and TruthBus.
   - Acceptance: SR-PLT-01/02, single-thruster sign test, step-halving tolerance.
3. **Cross-model check:** feed an identical issued-command sequence to Simulink and to `src/dynamics.py`. Acceptance: ψ and r agree within a tolerance declared *before* the run, and the first divergent sample is reported.
4. **Matched episodes** H0, H1, F1 (30/50/70 %) and F2, plus ORC, with the same reference and exogenous history:
   - PID, nominal allocation, recovery disabled;
   - then the ORC oracle run;
   - with and without dither.
   - Acceptance (VVP §2): at least one recoverable case where reallocation improves the **P-3 score**, and at least one interval where the evidence separates causes. Also mark one interval of genuine ambiguity.
5. **Classical severity estimate feasibility:** lock-in amplitude against (1 − a) on F1 episodes, then fit and residual check. Acceptance: monotone relationship and error bars reported. If it fails, P-4 needs a different policy.
6. **Measurement-corrected healthy predictor** with a causality test (SR-DIA-02 pattern from `tests/`).
7. **Figure answering the three feasibility questions** (brief §16) from the Simulink run. Python is the cross-check only (D-003).

Estimated effort: 15–25 h at ~10 h/week, so about 2–3 weeks. This is a planning estimate, not a commitment. Steps 1, 3, 5 and 6 can start before the `.slx` exists.
