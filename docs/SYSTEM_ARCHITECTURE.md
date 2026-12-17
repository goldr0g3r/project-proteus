# System Architecture and Interfaces
Version 0.1 · 17 Dec 2026 · Based on `rov_architecture.png` (16 Dec) and `Fossen_ROV_Plant.png` (13 Dec).

## 1. Functional blocks and placement
| Block | Runs on (initial → later) | Owns |
|---|---|---|
| Scenario runner + yaw plant + fault injector | PC, Simulink | State, hidden faults, truth bus |
| Sensor models | PC, Simulink | Gyro (noise, bias, delay), synthetic visual rate, validity |
| Healthy predictor | PC (Simulink/Python) | r_pred from issued commands only |
| B5 features + classifier/rules | PC Python → optionally STM32 C | DiagnosticResult |
| Heading controller, allocator, A2 | Simulink reference → portable C host (SIL) → STM32 (PIL) | Permission, mode, final commands |
| FreeRTOS + adapters | STM32 | Scheduling, I/O, timeouts, timing |
| ROS 2 (container) | PC | Orchestration, logging, replay (not on critical path at first) |
| Evaluator | PC offline | Joins truth + outcomes; metrics, figures |

Every result states where predictor, vision, features, inference and supervision actually ran.

## 2. Plant (reduced yaw model)
    ψ̇ = r                                            [rad/s]
    J_eff·ṙ = Σᵢ bᵢ·aᵢ·fᵢ + τ_ext − D₁·r − D₂·|r|·r   [N·m]
    Tᵢ·ḟᵢ = Fᵢ(uᵢ) − fᵢ                               [N]

Omitted vs 6-DOF Fossen (`M ν̇ + C(ν)ν + D(ν)ν + g(η) = τ`): surge/sway/roll/pitch coupling, Coriolis terms, restoring forces, current as relative velocity. A yaw-only result supports a heading claim only.

**Signed geometry (assumed, pending real layout).** Two forward-facing thrusters at (x, y) = (0, −ℓ) port and (0, +ℓ) starboard, direction (d_x, d_y) = (1, 0). Moment arm bᵢ = xᵢ·d_y − yᵢ·d_x:
- port: b = −(−ℓ)·1 = +ℓ → positive port thrust turns the nose to starboard (positive yaw). Intuition: pushing the left side forward swings the bow right.
- starboard: b = −ℓ.
Verification: SR-PLT-02 single-thruster test.

## 3. Simulink structure (to be built by Anandhu)
`proteus_mil.slx` top level, fixed-step, all rates explicit:
1. `Reference` → ψ_ref schedule (from scenario JSON)
2. `Controller_A2` (reference implementation; later swapped for C S-function in SIL)
3. `Actuators` → command limits, Fᵢ map, lag Tᵢ, **hidden aᵢ** applied to lagged force
4. `YawDynamics` → moment sum, damping, 1/J_eff, integrators
5. `Disturbance` → τ_ext from pre-generated time series
6. `Sensors` → gyro (bias, noise, delay, dropout), synthetic visual rate + validity
7. `HealthyPredictor` → nominal params only, issued commands only
8. Buses: `MeasBus` (online) and `TruthBus` (evaluation only; never wired into 2 or 7)
9. Logging → export script writes episode CSV + JSON manifest

## 4. Interfaces (v0, to become `docs/interfaces/*.md` with field tables)
| Interface | From → To | Key fields |
|---|---|---|
| MeasurementFrame | Sensors → Controller/A2, B5 | seq, t, ψ_est+valid, r_gyro+valid, r_vis+valid+age, ψ_ref, operator flags |
| IssuedCommand | A2 → Plant, Predictor, B5 | seq, t, u_port, u_stbd (after policy, saturation, rate limit, before hidden loss) |
| DiagnosticResult | B5 → A2 | evidence_end_t, gen_t, seq, method_ver, class, score, valid, abstain, reason, suspect_ch |
| ControlResult | A2 → log | seq, mode, reason, permission, τ_req, bounds, commands, saturation, exec timestamps |
| EvaluationTruth | Plant → Evaluator only | fault id, aᵢ, bias, τ_ext, true ψ/r, onset |

Serial bench link (PIL) adds framing, version, length, little-endian, CRC, sequence, timestamps, timeout and resync; specified before PIL.

## 5. Firmware layering
`firmware/app/{controller,allocator,a2}`: pure C11 step functions, fixed-size state. `firmware/ports/host`: SIL harness (file/socket I/O). `firmware/ports/stm32`: FreeRTOS tasks, HAL UART, timers. If Nereid's VehicleMode is reused, A2 integrates through its single permission path.

## 6. AI/ML lifecycle integration
Iterative loop: data spec → generate (MIL) → features → train → calibrate → select thresholds (dev groups) → freeze artefact (`ml/artefacts/<version>/`: class order, scaler, weights, calibration, thresholds) → replay check → closed-loop MIL → C export + parity (SIL) → PIL. Any change to features or data definition bumps the version and re-enters at "generate".
