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
