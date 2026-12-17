# Development Roadmap
Version 0.1 · 17 Dec 2026 · Dates are planning targets (IST) from the context brief, not confirmed academic deadlines. Start from the earliest missing evidence regardless of the calendar.

## Lifecycle: an adapted V-model with an early feasibility spike
```
 1 Problem ─────────────────────────────────────────────── 13 Dissertation / paper
  2 Literature + gap ─────────────────────────────── 12 Experimental validation (4 policies)
   3 ConOps ────────────────────────────────────── system validation vs ConOps scenarios
    4 System requirements ──────────────────── 11 HIL (optional) / 10 PIL
     5 Architecture + interfaces ───────── 9 SIL (integration)
      6 Plant + maths ──────────── 7 MIL
           8 Software implementation + unit tests (bottom of the V)
   AI/ML loop (iterative) plugs into 7, 9, 10 and 12.
   EXP-000 feasibility spike cuts across 1→7 now, before documents are "complete".
```
Each left-side level is verified by the right-side level opposite it. Documents are v0.1 and get revised by evidence; they are not gates that block experiments.

## Phases and gates
| Phase | Target | Exit evidence (gate) |
|---|---|---|
| P0 Foundation | 17–19 Dec | These docs reviewed; repo created; decisions D-001…D-012 accepted or changed |
| P1 Feasibility EXP-000 | by 19–22 Dec | Signed geometry; params JSON v0; Simulink yaw plant v0 passing SR-PLT-01/02; H0/H1/F1/F2 matched traces; oracle recovery run; figure answering the three feasibility questions. **Go / adjust / A1 decision** |
| P2 SIL baseline | 20–26 Dec | Portable C controller+allocator+A2 with unit tests (SR-SUP-01..04); SIL closed loop vs MIL on same inputs; classical rules stub |
| P3 Board loop + pilot data | 27 Dec–2 Jan | STM32 heartbeat → closed PIL loop (SR-EMB-02); 48-episode pilot dataset with manifests |
| P4 Freeze baseline | 3–9 Jan | Reproduce reference run from clean checkout; frozen features, groups, loader (one command) |
| Buffer | 10–14 Jan | Defects, guide review |
| P5 ML + comparison | 15 Jan–8 Apr | Train LR, audit leakage, calibrate, 4 policies in replay then closed loop, stress, vision ablation, C port, PIL repeat, locked-test evaluation |
| P6 Optional HIL | 9–15 Apr | Only with suitable timing and I/O |
| P7 Write-up | 16 Apr–6 May | Results regenerated from clean checkout, dissertation, viva |

Literature review (step 2) runs continuously at ~2 h/week from P0, with a first matrix of ~10 papers before the proposal is submitted.

## Deferral order if time is short
HIL → 6-DOF → extra models → dashboards/ROS 2 polish → physical vision bench (keep synthetic vision + honest label). Protect: credible baseline, 4-policy comparison, group-independent data, causality, one genuine board feedback loop.

## Next 3 actions
1. Anandhu reviews this foundation and answers the open questions in STATUS.md.
2. Create the repository and commit these files.
3. EXP-000 step 1: fill `config/params/` v0 (assumed values, marked) and do the geometry sign check by hand, then in Simulink.
