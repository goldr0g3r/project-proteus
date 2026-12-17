# Project Charter: PROTEUS
Version 0.1 · 17 Dec 2026 · Status: proposed

## Purpose
Produce a defensible M.Tech dissertation, and a reusable research platform, on **when an ROV should authorize fault-specific thrust reallocation under ambiguous evidence**.

## Research question
At a comparable rate of successful heading recovery from physically recoverable thruster faults, can a learned diagnostic that may abstain (L-A) reduce incorrect thrust reallocations compared with a classical residual diagnostic that may also abstain (C-A)?

## Objectives
| ID | Objective | Measured by |
|---|---|---|
| O1 | Show the ambiguity is real and sometimes resolvable in a reduced Fossen yaw plant | EXP-000 feasibility figure (H0, H1, F1, F2 + oracle) |
| O2 | Build a classical and a learned B5 with the same inputs and abstention option | Frozen models + development risk/coverage curves |
| O3 | Build A2 as a deterministic portable-C supervisor with final authority | Requirement tests SR-SUP-* passing in SIL and on STM32 |
| O4 | Compare C-F, C-A, L-F, L-A in matched closed loop on locked test groups | Wrong-reallocation rate at matched recovery, with paired uncertainty |
| O5 | Make the vision contribution measurable | With/without-vision ablation on gyro-bias confusion and wrong actions |
| O6 | Show the decision logic runs on a real board in the loop | PIL trace: sensor packet → board decision → next plant state |

## In scope
Yaw-only reduced Fossen plant in Simulink; one named thruster effectiveness loss; external yaw moment; gyro bias; camera-derived yaw rate (synthetic first, bench later); PD heading control; bounded allocation; A2; logistic regression; MIL → SIL → PIL; HIL if feasible.

## Out of scope (primary experiment)
6-DOF results, position control, arbitrary thruster localisation, simultaneous faults, RL, end-to-end learned control, underwater object detection, building a vehicle, Project Legion, in-water claims.

## Success criteria
The dissertation succeeds if it answers the question with evidence, **including** a classical win or an inconclusive result, plus a clear account of what the sensors can and cannot distinguish.

## Roles
| Who | Role |
|---|---|
| Anandhu | Owner, researcher, final decision maker, owns Simulink models and all claims |
| Academic guide / BITS | Approves proposal and dissertation (names and dates TBD) |
| Claude (Code + Projects) | Collaborator, mentor, architect, implementer, critical reviewer |
| OpenAI Codex | Implementer on scoped tasks under `AGENTS.md` |

## Constraints (summary; detail in ASSUMPTIONS_AND_CONSTRAINTS.md)
~10 h/week alongside a full-time job · laptop (Ryzen 7 4800H, 24 GB, RTX 3050 4 GB) · STM32 Nucleo-144 · no pool, thrust stand, DVL or RPM feedback guaranteed · official academic deadlines not yet confirmed.

## Top risks
| Risk | Effect | Mitigation |
|---|---|---|
| Causes are not distinguishable with available signals | No informative comparison | EXP-000 first; design excitation (command reversal); A1 reserve |
| No recoverable cases (nominal controller already copes, or no authority left) | Reallocation adds nothing | Oracle run in EXP-000; adjust geometry/limits honestly, report if not |
| Time overrun | Missed submission | Feasibility before paperwork; defer HIL, 6-DOF, extra models first |
| Board bring-up slips | No PIL evidence | Start bring-up early; keep reproducible host SIL result |
| MATLAB/Simulink access or automation problems | Plant blocked | Python yaw reference from same equations as contingency (DECISION_LOG D-003) |
| Data leakage / non-causal features | Invalid results | Causality tests SR-DIA-02, group splits, locked test set |
