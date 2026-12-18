# Assumptions and Constraints
Version 0.1 · 17 Dec 2026 · Each assumption has an owner and a way to retire it. Provenance classes: measured / manufacturer / calculated / assumed / estimated.

## Assumptions (A)
| ID | Assumption | Provenance | Affects conclusion? | How to retire |
|---|---|---|---|---|
| A-01 | Two horizontal forward-facing thrusters at ±ℓ give yaw; ℓ, limits, lag are placeholders | assumed | Yes (authority, identifiability) | Layout type fixed by D-014 (G2, surge held at zero); ℓ, limits and lag still assumed until a real vehicle is measured |
| A-02 | Yaw-only dynamics adequate for the heading claim | assumed | Yes (scope of claim) | State omitted couplings; optional 3-DOF check later |
| A-03 | Effectiveness loss acts multiplicatively on lagged force | assumed | Moderate | Document; sensitivity run applying it to steady thrust |
| A-04 | External load = prescribed yaw moment time series, not a current/tether model | assumed | Yes (realism of confounder) | Label as equivalent load; include steady, varying, confounding |
| A-05 | Gyro fault = additive bias step/ramp | assumed | Moderate | Bench IMU recording with injected bias (hybrid evidence) |
| A-06 | Visual yaw rate initially synthetic (delay, noise, dropout) | assumed | Yes for CV claim | Bench camera pipeline (P5 week 7–8) |
| A-07 | 20 Hz diagnostic, 40-sample window, 8 features, logistic regression | working choice | Moderate | Revisit only with evidence |
| A-08 | PD controller with frozen gains is adequate baseline | working choice | Moderate | Tune once in MIL, freeze; add I only if steady load demands |
| A-09 | Heading estimate = integrated gyro from known initial heading (no compass) | assumed | Yes in F2 | Decide in EXP-000; any compass is a labelled extra sensor |
| A-10 | Simulink available with automation from MATLAB scripts | assumed | Blocks plant if false | Anandhu confirms release + licence |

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
