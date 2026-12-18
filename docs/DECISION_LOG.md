# Decision Log
Append-only. Status: Proposed → Accepted / Rejected / Superseded (by D-xxx). Only Anandhu moves a decision to Accepted. Agent recommendations stay Proposed until then.

Format: **D-nnn · date · status** · Decision · Why · Alternatives rejected · Revisit if

---
**D-001 · 2026-11/12 · Accepted (prior planning)** · Dissertation is a separate project from Nereid ROV; reuse components selectively. · Own requirements, evidence and traceability. · Keep inside Nereid (mixes evidence). · —

**D-002 · 2026-12 · Accepted (prior planning)** · Primary topic B5 + A2 on one-axis heading; A1 reserve. · Smallest experiment that answers the RQ. · Swarm/RL/station keeping (Legion scope). · EXP-000 shows no recoverable or distinguishable cases.

**D-003 · 2026-12-17 · Proposed** · Simulink is the single authoritative plant. Python holds only a small yaw-ODE reference for analytic/numerical cross-checks, not reported results. · Matches Anandhu's preference; avoids two simulators drifting. · Two full simulators (double maintenance); Python-only (loses preferred tool). · Simulink licence/automation blocks progress → Python yaw plant becomes authoritative by new decision.

**D-004 · 2026-12-17 · Proposed** · Parameters live only in `config/params/*.json` with value, SI unit, provenance, source, range; MATLAB reads via `jsondecode`, Python via `json`. Truth and nominal in separate files. · One source both tools read natively; provenance makes assumptions visible. · YAML (no native MATLAB reader); `.m` param files (Python can't read). · —

**D-005 · 2026-12-17 · Proposed** · `AGENTS.md` is the canonical agent rulebook; `CLAUDE.md` imports it with `@AGENTS.md` and adds only Claude-specific notes. · Codex reads AGENTS.md, Claude Code reads CLAUDE.md; one source prevents conflicting rules. · Two independent files (drift). · —

**D-006 · 2026-12-17 · Proposed** · `.slx` edited by Anandhu only; agents write `.m` scripts and block-level specs. · Binary diffs unreviewable; viva defensibility; learning goal. · Agents edit .slx; programmatic model generation (opaque to learn from). · Model building becomes the bottleneck.

**D-007 · 2026-12-17 · Proposed** · Raw data/recordings outside Git; commit manifests with SHA-256 and regeneration command. Storage location TBD (local disk + backup to start). · Keeps repo small; reproducibility via manifest. · Git LFS/DVC now (premature for pilot size). · Dataset > ~1 GB or needs sharing → evaluate DVC.

**D-008 · 2026-12-17 · Proposed** · EXP-000 episode logs: one CSV per episode (observable, decisions, truth as separate files) + JSON manifest. · Easy to inspect in MATLAB/Python while learning. · Parquet/MAT now. · Pilot dataset (P3): reconsider Parquet.

**D-009 · 2026-12-17 · Proposed** · Feasibility first: EXP-000 proceeds in parallel with v0.1 docs; docs revised from evidence. · Paperwork must not delay the first result. · Complete all docs before modelling. · —

**D-010 · 2026-12-17 · Proposed** · Git workflow: `main` reviewed; branch per task `<agent>/<topic>`; small PRs listing requirement IDs and observed evidence; every session appends a STATUS handover. · Several agents, one truth. · Direct commits to main. · —

**D-011 · 2026-12-17 · Proposed** · Requirement IDs `SR-<AREA>-nn`; traceability in `docs/traceability.csv`. · Lightweight, diffable, tool-free. · Requirements tool (overhead). · —

**D-012 · 2026-12-17 · Proposed** · Firmware: C11, CMake, host unit tests with a small framework (Unity proposed), arm-none-eabi for STM32; no dynamic allocation. · Same app source on host and board. · C++ / Embedded Coder generated code (less defensible, licence). · Nereid already uses a different framework worth reusing.

**D-013 · 2026-12-17 · Proposed** · ML artefacts versioned in `ml/artefacts/<ver>/` (class order, scaler, coefficients, calibration, thresholds) and treated as frozen inputs to SIL/PIL. · Same model across Python, C and board. · Retrain per stage. · —

**D-014 · 2026-12-18 · Accepted (Anandhu, after EXP-000 review)** · Design-vehicle geometry is **G2**: two parallel forward-facing horizontal thrusters at (0, ∓ℓ), with net surge force held at zero by the allocator during heading control. Dimensions and limits remain `assumed` (ℓ = 0.2 m in EXP-000). · EXP-000 (`experiments/EXP-000-geometry-feasibility/README.md` §6): smallest change to the planned plant (same two channels, one added surge state); fault-aware allocation changes outcomes (≈5× less unintended force, ≈10× less drift than nominal allocation at loss ≥ 30 %), so the research question has something at stake; wrong reallocation is costly, so B5 matters; port/starboard identification possible with dither. · G1 (surge free: nominal allocation already reaches the degraded envelope, nothing at stake); G3 (4 vectored thrusters: more work, fault narrowed only to a pair, kept as a possible extension); G4 Nereid (no documented geometry at nereid-rov `722f11f`). · Nereid's measured layout becomes available and differs materially; or EXP-001 Simulink plant disagrees with the EXP-000 reference beyond its declared tolerance. Scope only: proposals P-2…P-8 are not decided by this entry.
