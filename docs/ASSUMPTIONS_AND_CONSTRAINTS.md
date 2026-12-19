# Assumptions and Constraints
Version 0.2 · 18 Dec 2026 (D-014…D-021 applied) · Each assumption has an owner and a way to retire it. Provenance classes: measured / manufacturer / calculated / assumed / estimated.

## Assumptions (A)
| ID | Assumption | Provenance | Affects conclusion? | How to retire |
|---|---|---|---|---|
| A-01 | Two horizontal forward-facing thrusters at ±ℓ give yaw (G2, D-014); ℓ, limits, lag are placeholders | assumed | Yes (authority, identifiability) | Layout type fixed by D-014 (G2, surge held at zero); ℓ, limits and lag still assumed until a real vehicle is measured |
| A-02 | Decoupled yaw + surge dynamics (no Coriolis/added-mass coupling, no sway: G2 produces no lateral force) adequate for the heading claim and for scoring unintended surge | assumed | Yes (scope of claim) | State omitted couplings; optional 3-DOF check later |
| A-03 | Effectiveness loss acts multiplicatively on lagged force | assumed | Moderate | Document; sensitivity run applying it to steady thrust |
| A-04 | External load = prescribed yaw moment time series, not a current/tether model | assumed | Yes (realism of confounder) | Label as equivalent load; include steady, varying, confounding |
| A-05 | Gyro fault = additive bias step/ramp | assumed | Moderate | Bench IMU recording with injected bias (hybrid evidence) |
| A-06 | Visual measurements initially synthetic (delay, noise, dropout, field of view). Roles per D-020: camera-only yaw rate (no gyro input, aligned by capture time) is B5's independent cross-check; target-referenced heading feeds the heading estimator | assumed | Yes for CV claim | Bench camera pipeline (P5 week 7–8) |
| A-07 | 20 Hz diagnostic, 40-sample window, 8 features, logistic regression | working choice | Moderate | Revisit only with evidence |
| A-08 | PID with conditional-integration anti-windup and bumpless transfer at allocator switches, gains frozen, is the baseline for all four policies (D-015) | working choice | Moderate | Tune once in MIL, freeze; PD only as a labelled sensitivity case |
| A-09 | Heading estimate = gyro fused with camera heading from a stationary target (2-state filter on ψ and gyro bias, delayed measurement); gyro-only propagation while the target is out of view (D-020). Gyro-only (S1) is an ablation | assumed | Yes in F2 | Bench target-visibility envelope; any compass is a labelled extra sensor |
| A-10 | Simulink available with automation from MATLAB scripts | assumed | Blocks plant if false | Observed 2026-12-19 on the laptop: MATLAB R2026b Update 3, Simulink licensed, `matlab -batch` automation works. Anandhu confirms this is the release to freeze |
| A-11 | A small common-mode dither (≈ 3 N, 0.5 Hz, ≈ ±4 cm surge) is acceptable for the task, and a causal maneuver gate suppresses post-maneuver false alarms (D-018) | assumed | Yes (identifiability) | Design and test the gate in MIL; operator acceptance stated as a limit |
| A-12 | Dither lock-in amplitude scales with (1 − a) closely enough to estimate severity with a usable lower bound (D-017) | assumed | Yes (A2 permission) | Calibrate on dev groups across loads; report estimator error |

## Constraints (C)
| ID | Constraint |
|---|---|
| C-01 | ~10 focused h/week alongside full-time work |
| C-02 | Laptop: Ryzen 7 4800H, 24 GB, RTX 3050 4 GB; CPU-friendly experiments |
| C-03 | Linux host; ROS 2 only inside Podman/Distrobox |
| C-04 | STM32 Nucleo-144 (exact part to confirm; Nereid documents NUCLEO-F412ZG) |
| C-05 | No guaranteed pool, vehicle, thrust stand, DVL, sonar, RPM or current feedback |
| C-06 | Separate project from Nereid; reuse only what is understood, tested and traced |
| C-07 | Official deadlines, format and guide requirements unknown; must not be invented |

## Unknowns to resolve (TBD register)
Actual geometry and actuator limits · heading reference source · parameter values and ranges · sample periods and solver · evidence timeout and persistence values · evaluation thresholds · MATLAB release/toolboxes · board part number · camera and IMU models, rates, clocks · academic calendar and CV-specialization criteria.
EXP-000 placeholders (all `assumed`, listed with ranges in `experiments/EXP-000-geometry-feasibility/params_exp000.json`): thrust limits 40 N fwd / 30 N rev, lag 0.1 s, yaw inertia and damping, surge/sway mass and damping, PID design bandwidth, diagnosis delay 2 s, allocator priority weight, dither 3 N at 0.5 Hz, camera rate/delay/noise/FOV, gyro bias and noise. Nereid thruster geometry (not documented at nereid-rov `722f11f`).
