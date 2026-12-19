# Simulink G2 plant v0: block-level specification

**For:** Anandhu, who builds `simulation/simulink/proteus_plant_g2.slx` by hand (D-006).
**Implements:** SR-PLT-01, -02, -03 and -05; `docs/SYSTEM_ARCHITECTURE.md` §2; geometry D-014.
**Parameters:** `config/params/plant_truth_g2.json` and `sim_g2.json`.
**Tests:** `simulation/simulink/tests/test_plant_g2.m`. These are already written, and the harness is self-tested against the Python reference.

This model is the **open-loop plant only**: no controller, allocator, sensors or predictor. Those blocks are added later around it as `proteus_mil.slx`. The reason for building it alone first is that open-loop errors such as sign, unit, lag or saturation mistakes are easy to see here. Inside a closed loop, the controller would partly hide them.

## 1. What the model computes (intuition first)
- **Thrusters.** Each thruster is told a thrust in newtons. It can't deliver more than +40 N forward or 30 N reverse, and it takes about 0.1 s to spool up. A hidden effectiveness `a`, between 0 and 1, then scales what it actually delivers. That is the "weak thruster" fault.
- **Yaw.** The port thruster sits 0.2 m to the left of the centreline. Pushing it forward swings the nose right, which is positive yaw. Water resists turning: linearly at low speed, with the square of the rate at higher speed. An external yaw moment `tau_ext` stands for a tether or current.
- **Surge.** Both thrusters push the vehicle forward. Surge exists here only so we can measure the *unintended* forward drift a reallocation causes (D-016). Nothing on the vehicle measures it.
- **Position.** North and east position follow from surge speed and heading. They are used for evaluation only.

**Worked example (port_step scenario).** 10 N on the port thruster alone:
- moment M = 0.2 m × 10 N = 2 N·m;
- steady yaw rate solves 3r² + 0.5r = 2, giving r = 0.737 rad/s (about 42 °/s);
- steady surge solves 25u² + 4u = 10, giving u = 0.558 m/s.

The test harness checks exactly these numbers.

## 2. Equations (SI)
| state | equation | unit |
|---|---|---|
| ψ | ψ̇ = r | rad |
| r | J·ṙ = l·(a_p·f_p − a_s·f_s) + τ_ext − D1·r − D2·\|r\|·r | rad/s |
| u | m·u̇ = (a_p·f_p + a_s·f_s) − X_u·u − X_uu·\|u\|·u | m/s |
| n, e | ṅ = u·cos ψ, ė = u·sin ψ | m |
| f_p, f_s | T·ḟ = sat(u_cmd) − f, where sat clips to [−f_max_rev, +f_max_fwd] | N |

Assumptions to state in the dissertation (A-02, A-03):
- no surge–yaw coupling (no Coriolis or added-mass cross terms) and no sway;
- the effectiveness `a` multiplies the **lagged** force, not the command;
- ψ is **continuous**, not wrapped. Wrapping belongs to the controller (SR-CTL-01). A plant that wraps ψ would break the n/e kinematics checks only where ψ crosses ±π.

## 3. Top level and interfaces
**Root Inports, in this order.** The harness feeds `[t, U]` via `setExternalInput`, so the order matters.

| # | name | unit | dims | meaning |
|---|---|---|---|---|
| 1 | u_port_cmd | N | 1 | port thrust command, before saturation |
| 2 | u_stbd_cmd | N | 1 | starboard thrust command |
| 3 | a_port | – | 1 | hidden effectiveness, port |
| 4 | a_stbd | – | 1 | hidden effectiveness, starboard |
| 5 | tau_ext | N·m | 1 | external yaw moment |

All five are inputs held constant over each step (zero-order hold). In each Inport, set **Interpolate data = off**, so they match the Python reference.

**Root Outports.** The harness reads these **by name** from the `yout` Dataset, so set each Outport's signal name exactly as below.

| # | name | unit |
|---|---|---|
| 1 | psi | rad |
| 2 | r | rad/s |
| 3 | u | m/s |
| 4 | n | m |
| 5 | e | m |
| 6 | f_port | N (lagged, before loss) |
| 7 | f_stbd | N |
| 8 | fe_port | N (a_port·f_port) |
| 9 | fe_stbd | N |

**Parameters.** Read every parameter from a workspace struct `P`, never typed into a block. Inside the model this is `P.yaw.J_eff`, `P.thruster.tau_lag` and so on. The harness injects `P` with `SimulationInput.setVariable`. For interactive use, set the model's PreLoadFcn to:

```matlab
addpath(fullfile(fileparts(which('proteus_plant_g2')),'..','..','tools','params'));
P = load_proteus_params('plant_truth_g2','plant_truth');
```

## 4. Subsystems
| subsystem | inputs → outputs | contents | initial condition |
|---|---|---|---|
| `Actuators` | u_port_cmd, u_stbd_cmd, a_port, a_stbd → f_port, f_stbd, fe_port, fe_stbd | Saturation [−P.thruster.f_max_rev, P.thruster.f_max_fwd] → first-order lag (Integrator on (sat − f)/T) → Product with a | f = 0 N |
| `YawDynamics` | fe_port, fe_stbd, tau_ext → r, psi | M = l·fe_port − l·fe_stbd + tau_ext; ṙ = (M − D1·r − D2·\|r\|·r)/J; two Integrators | r = 0, ψ = 0 |
| `SurgeDynamics` | fe_port, fe_stbd → u | X = fe_port + fe_stbd; u̇ = (X − X_u·u − X_uu·\|u\|·u)/m; Integrator | u = 0 |
| `Kinematics` | u, psi → n, e | u·cos ψ and u·sin ψ → Integrators | n = e = 0 |

- **Lag:** build it from an Integrator, not a Transfer Fcn block, so the state `f` can be logged and initialised explicitly.
- **Effectiveness:** use a Product after the Integrator, not before the Saturation. This is the A-03 choice, and a test checks it: `port_loss_50` expects f_port = 10 N but fe_port = 5 N.

## 5. Solver and sample time
- **Solver:** fixed-step `ode4` (Runge–Kutta), step `S.simulation.dt` = 0.005 s, taken from `sim_g2.json`. The harness also runs at 0.0025 s for SR-PLT-05.
- **Why ode4 at 5 ms:** the fastest dynamics are the thruster lag (0.1 s) and the yaw rate at saturation (J/(D1 + 2·D2·r) ≈ 0.03 s). That gives about 5 or more steps per time constant, and RK4 error is far below the cross-check tolerance. If you pick another solver, record it in `sim_g2.json` `_meta.solver` and expect the tolerances in `compare_to_reference_g2.m` to need justification.
- **No variable-step solver.** SIL and PIL need a fixed tick.

## 6. Verification
Run from the repo root:

```bash
matlab -batch "cd simulation/simulink/tests; test_plant_g2('slx')"
```

| check | scenario | pass criterion | catches |
|---|---|---|---|
| SR-PLT-02 signs | port_step, stbd_step | port → r > 0, stbd → r < 0, both → u > 0 | swapped or negated arm |
| lag | port_step | f(0.5 s + T) = 63.2 % of 10 N (±1 %) | lag built as rate limit or wrong T |
| no yaw from common mode | common_mode | max\|r\| < 1e-9 | asymmetric arms |
| steady yaw / surge | differential, port_loss_50, external_load | analytic quadratic-damping root (±0.1 %) | missing \|r\| in D2, wrong J or D |
| loss placement | port_loss_50 | f_port = 10 N, fe_port = 5 N | loss applied to command instead of lagged force |
| saturation | saturation | +40 N / −30 N | limits swapped or symmetric |
| kinematics | turn_and_surge | n, e equal ∫u cos ψ, ∫u sin ψ (1 mm) | sin/cos swapped, wrapped ψ |
| cross-check | all 8 | max error vs Python ≤ 1e-3 rad, rad/s, m/s, N; ≤ 5 mm | anything the above miss |
| SR-PLT-05 | turn_and_surge at dt and dt/2 | max ψ, n, e difference < 1e-4 | step too coarse |

- **Expected values:** the analytic checks compute their expectations from `P`. Only the cross-check uses the Python traces (`tests/plant/reference/`, regenerated by `simulation/python_ref/make_reference_traces.py`).
- **Harness self-test:** `selftest_plant_harness.m` replays those traces (all 25 checks pass) and a mirror-image copy (12 checks fail). That shows the harness can tell a right plant from a wrong one before your model exists.

**Verification plot to keep (your evidence):** for `turn_and_surge`, overlay Simulink and Python ψ, r, u and the n–e path. Add the commands, and a_stbd stepping to 0.7 at 4 s.

## 7. Not in this model yet
Sensors, controller, allocator, A2, predictor, scenario runner, and logging to episode CSV. Those come with `proteus_mil.slx` in the next step.
