# PROTEUS

**Fault Diagnosis and Graceful Degradation for ROV Heading Control**
M.Tech AI/ML dissertation, BITS Pilani WILP (Anandhu Prakash).

PROTEUS asks one question: when an ROV turns more slowly than expected, can a learned
diagnostic that may abstain (B5) reduce *wrong thrust reallocations* compared with a
classical residual method that may also abstain, at a comparable rate of successful
heading recovery, when both feed the same deterministic embedded supervisor (A2)?

> Status: **foundation v0.1, proposed, under review.** Nothing in this repository has run yet.
> See [STATUS.md](STATUS.md) for the last verified milestone and the next unmet check.

## Where to start

| You want to | Read |
|---|---|
| Know what is true right now | `STATUS.md` |
| Understand the research | `docs/RESEARCH_PROPOSAL.md` |
| Work in the repo (human or agent) | `AGENTS.md` (Claude Code also reads `CLAUDE.md`) |
| See why something is the way it is | `docs/DECISION_LOG.md` |
| See what must be true and how we check it | `docs/SYSTEM_REQUIREMENTS.md`, `docs/VERIFICATION_VALIDATION_PLAN.md` |

## Repository map

```
proteus/
├── README.md  STATUS.md  AGENTS.md  CLAUDE.md
├── docs/                 charter, proposal, ConOps, requirements, architecture, V&V,
│   │                     roadmap, assumptions, decision log
│   ├── interfaces/       versioned interface contracts (MeasurementFrame, DiagnosticResult, ...)
│   ├── traceability.csv  requirement → test → evidence
│   └── guide_feedback/   supervisor/guide comments, dated
├── references/           bibliography.bib, literature_matrix.csv, reading notes
├── config/               THE single parameter source (JSON, with units + provenance)
│   ├── params/           plant truth, nominal (controller/predictor), geometry
│   ├── scenarios/        episode definitions and seeds
│   └── scoring/          frozen metric definitions
├── simulation/
│   ├── simulink/         authoritative plant + MIL harness (.slx owned by Anandhu)
│   ├── matlab/           .m scripts: load params, run scenarios, export logs
│   └── python_ref/       small yaw ODE reference for numerical cross-checks only
├── firmware/
│   ├── app/              portable C: controller, allocator, A2, (later) features + inference
│   ├── ports/host/       SIL build
│   ├── ports/stm32/      FreeRTOS + HAL adapters (PIL)
│   └── tests/            unit tests against vectors
├── ml/                   features, training, calibration, export to C, parity tests
├── vision/               camera rotation-rate pipeline and bench calibration
├── ros2/                 container + thin orchestration/logging (added when needed)
├── experiments/          one folder per experiment: EXP-000_feasibility/, ...
│                         each has README (question, config, command, acceptance) + run log
├── results/              generated figures/tables; regenerated from experiments, never hand-edited
├── data/                 manifests + checksums only; raw data lives outside Git
├── tools/                repo scripts (checks, manifest hashing, report builders)
└── dissertation/         chapter drafts, figures, viva notes
```

Folders are created when their first real file exists. An empty folder claims nothing.
