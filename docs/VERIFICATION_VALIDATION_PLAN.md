# Verification and Validation Plan
Version 0.2 · 18 Dec 2026 (D-014…D-021 applied)

**Verification** = did we build it right (requirements met at each stage). **Validation** = did we build the right thing (does the experiment answer the RQ under the ConOps scenarios).

## 1. Verification ladder
| Stage | What runs | Minimum saved evidence |
|---|---|---|
| MIL | Simulink plant + reference controller/A2 | Sign/unit checks, step-halving check, H0/H1/F1/F2 traces, feasible vs infeasible cases |
| UNIT | Portable C components vs vectors | Logs for wrap, bounds, reset, transitions, validity, persistence, timeout, inhibit |
| SIL | Host-compiled `firmware/app` + PC plant | Same-input comparison with MIL: declared tolerance, first divergent sample; independent closed loop |
| PIL | STM32 runs app core, PC runs plant (lockstep) | Bidirectional trace; changed board decision changes next state; timing distribution |
| BENCH | Real IMU/camera on controlled setup | Timestamps, calibration, dropout/latency, stated limits |
| HIL (opt.) | Firmware + drivers vs real-time plant via real I/O | Timing budget, overruns, I/O exercised, deadline results |

Rules: label lockstep PIL as lockstep; max observed time ≠ WCET; bench replay ≠ underwater validation; never describe a planned run as done.

## 2. Feasibility experiment EXP-000 (first, before the rest)
Same reference schedule (hold → turn → reversal → settle), initial conditions, nominal PID controller (D-015; the Python study in `experiments/EXP-000-geometry-feasibility/` used it too), recovery disabled.

| Episode | Hidden intervention | Inspect |
|---|---|---|
| H0 | Healthy, low load | Residual floor |
| H1 | Healthy + external yaw moment | Deficit mimicking F1 |
| F1 | Progressive loss on named thruster | Response vs suspect command; remaining authority |
| F2 | Gyro bias step/ramp | Gyro vs visual rate; feedback-induced real motion |
| ORC | F1 with oracle bounded reallocation | Does recovery improve true heading? (privileged, labelled oracle) |

**Acceptance:** at least one recoverable case where reallocation clearly helps, and at least one realistic interval where evidence distinguishes causes needing different actions; plus a marked interval of genuine ambiguity. If not: check geometry, signs, tuning, timing and excitation before anything bigger. If still not: report and consider A1.

## 3. Validation: the comparison experiment
Policies C-F, C-A, L-F, L-A + nominal-only + oracle references, matched initial conditions and exogenous histories.

**Metrics (definitions frozen before final evaluation in `config/scoring/`):** wrong reallocation rate (healthy-load and gyro-bias strata separately); unintended translation for every episode, wrong reallocations included: surge impulse ∫|F_x,net| dt [N·s] and surge drift [m], from truth (D-016; heading alone cannot see a wrong reallocation); successful recovery rate over independently selected recoverable episodes; detection and action delay; heading RMSE/peak/IAE on true wrapped error; coverage and selective risk; operational burden; embedded timing.

**Matched-recovery procedure:** sweep thresholds on dev groups → pick shared recovery target + tolerance on dev only → freeze → evaluate locked groups once → paired differences with group-level resampling → failure analysis by cause, severity, maneuver, load, visibility, margin.

**Freeze list (TBD now, fixed before P5 test):** heading band, recovery horizon, dwell, scoring start, minimum observation, feasibility policy, matching tolerance, missing-data treatment, evidence timeout, persistence values, translation metric and its weight in "successful recovery" (D-016), dither amplitude/frequency and maneuver-gate thresholds (D-018), severity-estimate validity threshold (D-017), YAW_PRIORITY entry/exit thresholds (D-021).

## 4. Traceability
`docs/traceability.csv`: req_id, test_id, stage, commit, config_hash, inputs, expected, observed, status, evidence_path. A requirement is "verified" only with a row whose status is pass and whose evidence path exists.

## 5. Vision ablation
Same method with and without visual inputs (S1 gyro-only as the ablation, S2 + S3 as the configuration under test, D-020), retrained/recalibrated per configuration on the same groups. Report gyro-bias confusion, wrong reallocations, recovery and coverage under clear, intermittent and prolonged-outage vision.
