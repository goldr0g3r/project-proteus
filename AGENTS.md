# AGENTS.md: rules for every contributor (Anandhu, Claude Code, Claude Projects, OpenAI Codex)

This file is canonical. `CLAUDE.md` imports it. If they disagree, this file wins; fix the drift.

## 1. Read order (keep context small)
1. `STATUS.md`: current state, next unmet check, last handover. Always.
2. The doc for your task only (table below). Do not rescan the whole repo or re-read the proposal every session.
3. The files you will touch and their tests.

| Task | Read |
|---|---|
| Plant / Simulink / parameters | `docs/SYSTEM_ARCHITECTURE.md` §Plant, `config/params/`, `docs/ASSUMPTIONS_AND_CONSTRAINTS.md` |
| Controller / allocator / A2 / C code | `docs/SYSTEM_REQUIREMENTS.md`, `docs/interfaces/`, `firmware/` |
| Features / ML / data | `docs/SYSTEM_REQUIREMENTS.md` §Diagnosis+Data, `ml/`, `data/` manifests |
| Experiment design / results | `docs/VERIFICATION_VALIDATION_PLAN.md`, `config/scoring/` |
| "Why is it like this?" | `docs/DECISION_LOG.md` |

## 2. Research invariants (do not change without a new DECISION_LOG entry approved by Anandhu)
- Scope: one ROV, yaw-only heading control, one **named** suspect thruster, gyro bias, external yaw moment. No swarm, RL, 6-DOF results, vehicle build, Project Legion, Nereid merge.
- B5 diagnoses (HEALTHY / THRUSTER_LOSS / GYRO_BIAS, output may be INSUFFICIENT_EVIDENCE with a reason code). **A2 has final authority** over propulsion. A learned output never overrides A2.
- Four policies C-F, C-A, L-F, L-A share inputs, controller gains, limits, validity checks and A2.
- **Causality:** online code may use only issued commands, measured/estimated signals and past data. Never: truth bus, injected severity, fault flags, labels, onset time, run IDs, future samples.
- Split by maneuver group **before** windowing or fitting. The final test groups are locked; nobody looks at them until methods are frozen.
- A classical win or an inconclusive result is a valid outcome. Do not tune toward a preferred answer.

## 3. Engineering invariants
- **One parameter source:** `config/params/*.json`. Every value has `value`, `unit` (SI), `provenance` ∈ {measured, manufacturer, calculated, assumed, estimated}, `source`, `range`. No magic numbers in `.slx`, `.m`, `.py` or `.c`.
- Truth parameters (`plant_truth`) and nominal parameters (`nominal`, used by controller/predictor) are separate files. Online code must never load `plant_truth`.
- **One authoritative plant:** Simulink (`simulation/simulink/`). `simulation/python_ref/` is a small cross-check of the same equations, never used for reported results unless DECISION_LOG says so.
- Frames: body forward-starboard-down, NED. Positive yaw = nose to starboard. Angles in rad, rates in rad/s, moments in N·m. Wrap heading error with `atan2(sin, cos)`.
- Portable C: C11, no dynamic allocation, fixed-size state structs, explicit init, a pure `step(inputs, state) -> outputs` per component. HAL/FreeRTOS/serial only in `firmware/ports/`. The same `firmware/app/` code builds for host and STM32.
- Same interface for classical and learned diagnosis (`docs/interfaces/DiagnosticResult`).

## 4. Ownership and editing rules
- `.slx` files are edited by **Anandhu only**. Agents propose block-level changes (inputs, outputs, units, sample times, ICs, verification plot) or write `.m` scripts that load params, run, test and export. Reason: binary diffs are unreviewable and Anandhu must defend the model.
- Project-specific maths and algorithms (plant equations, residuals, features, rules, A2 logic, metrics) must be explained in the PR/handover with intuition → small example → equation with units → test. If it can't be explained, it doesn't merge.
- One planning fact lives in one place. Change it there; link elsewhere. Don't duplicate.
- Generated outputs (`results/`) are reproduced by a script, never hand-edited.
- Raw data and recordings stay outside Git. Commit manifests with SHA-256 and the regeneration command.

## 5. Workflow
- `main` is always reviewed. Work on a branch per task: `<agent>/<short-topic>` (e.g. `codex/a2-timeout-tests`, `claude/exp000-plotter`, `anandhu/yaw-plant-v0`).
- Small PRs. Each PR states: requirement IDs touched, what was run, what was observed, what is still unverified.
- **Evidence words:** say "passed" only for a command you actually ran and saw pass. Otherwise "written, not run". Planned ≠ done. Simulation ≠ bench ≠ PIL ≠ in-water.
- Never invent citations, measurements, datasheet values, deadlines or approvals. Mark unknowns `TBD` and add them to `docs/ASSUMPTIONS_AND_CONSTRAINTS.md`.
- Before implementing something new, check DECISION_LOG and STATUS for a conflicting decision or in-progress branch. If two agents would touch the same component, stop and note it in STATUS.

## 6. End-of-session handover (append to STATUS.md §Handover, newest first, keep last 5)
```
Date / branch / commit
Objective
Files changed
Decisions or assumptions made (link DECISION_LOG if durable)
Commands actually run → observed result
Evidence location and limits
Next unmet check → expected result
```
