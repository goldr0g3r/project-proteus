# System Architecture and Interfaces
Version 0.2 · 18 Dec 2026 (D-014…D-021 applied) · Based on `rov_architecture.png` (16 Dec) and `Fossen_ROV_Plant.png` (13 Dec).

## 1. Functional blocks and placement
| Block | Runs on (initial → later) | Owns |
|---|---|---|
| Scenario runner + yaw plant + fault injector | PC, Simulink | State, hidden faults, truth bus |
| Sensor models | PC, Simulink | Gyro (noise, bias, delay), synthetic camera yaw rate and target heading (delay, field of view), validity |
| Healthy predictor | PC (Simulink/Python) | r_pred from issued commands and nominal parameters, corrected by measured yaw rate (D-019) |
| Heading estimator | Simulink reference → C | ψ̂ and gyro-bias estimate from gyro + target heading (D-020) |
| Severity estimator (classical) | PC → optionally C | â and lower bound from dither lock-in (D-017, D-018) |
| B5 features + classifier/rules | PC Python → optionally STM32 C | DiagnosticResult |
| Heading controller, allocator, A2 | Simulink reference → portable C host (SIL) → STM32 (PIL) | Permission, mode, final commands |
| FreeRTOS + adapters | STM32 | Scheduling, I/O, timeouts, timing |
| ROS 2 (container) | PC | Orchestration, logging, replay (not on critical path at first) |
| Evaluator | PC offline | Joins truth + outcomes; metrics, figures |

Every result states where predictor, vision, features, inference and supervision actually ran.

## 2. Plant (reduced yaw + surge model, G2 per D-014)
    ψ̇ = r                                            [rad/s]
    J_eff·ṙ = Σᵢ bᵢ·aᵢ·fᵢ + τ_ext − D₁·r − D₂·|r|·r   [N·m]
    m_u·u̇ = Σᵢ aᵢ·fᵢ − X_u·u − X_uu·|u|·u            [N]
    ṅ = u·cos ψ,  ė = u·sin ψ                         [m/s]
    Tᵢ·ḟᵢ = Fᵢ(uᵢ) − fᵢ                               [N]

Why surge is added: G2 holds net surge force at zero, but after a loss the nominal allocator no longer does, and that unintended surge is part of the score (D-016). Surge is evaluation-only (no DVL): nothing online measures it.

Omitted vs 6-DOF Fossen (`M ν̇ + C(ν)ν + D(ν)ν + g(η) = τ`): sway (G2 has no lateral force), roll/pitch, Coriolis and added-mass coupling between surge and yaw, restoring forces, current as relative velocity. The result supports a heading claim plus an indicative unintended-surge measure only. Cross-check reference: `experiments/EXP-000-geometry-feasibility/src/dynamics.py`.

**Signed geometry (assumed, pending real layout).** Two forward-facing thrusters at (x, y) = (0, −ℓ) port and (0, +ℓ) starboard, direction (d_x, d_y) = (1, 0). Moment arm bᵢ = xᵢ·d_y − yᵢ·d_x:
- port: b = −(−ℓ)·1 = +ℓ → positive port thrust turns the nose to starboard (positive yaw). Intuition: pushing the left side forward swings the bow right.
- starboard: b = −ℓ.
- surge: both thrusters push +x, so each contributes +aᵢfᵢ. Equal commands give pure surge and no yaw; that common-mode direction is the dither direction (D-018).
Verification: SR-PLT-02 single-thruster test (yaw and surge sign).

## 3. Simulink structure (to be built by Anandhu)
`proteus_mil.slx` top level, fixed-step, all rates explicit:
1. `Reference` → ψ_ref schedule (from scenario JSON)
2. `Controller_A2` (reference implementation; later swapped for C S-function in SIL)
3. `Actuators` → command limits, Fᵢ map, lag Tᵢ, **hidden aᵢ** applied to lagged force
4. `YawDynamics` → moment sum, damping, 1/J_eff, integrators
4a. `SurgeDynamics` → force sum, damping, 1/m_u, NED position (TruthBus only)
5. `Disturbance` → τ_ext from pre-generated time series
6. `Sensors` → gyro (bias, noise, delay, dropout), synthetic camera yaw rate and target heading + validity, capture and arrival time
7. `HealthyPredictor` → nominal params only, issued commands and measured yaw rate only (D-019)
8. Buses: `MeasBus` (online) and `TruthBus` (evaluation only; never wired into 2 or 7)
9. Logging → export script writes episode CSV + JSON manifest

## 4. Interfaces (v0, to become `docs/interfaces/*.md` with field tables)
| Interface | From → To | Key fields |
|---|---|---|
| MeasurementFrame | Sensors → Controller/A2, B5 | seq, t, ψ_est+valid, r_gyro+valid, r_vis+valid+capture_t+age, ψ_vis+valid+capture_t+age, ψ_ref, operator flags |
| SeverityEstimate | Severity estimator → A2 | evidence_end_t, gen_t, seq, suspect_ch, a_hat, a_lower, valid, reason |
| IssuedCommand | A2 → Plant, Predictor, B5 | seq, t, u_port, u_stbd, dither_component (after policy, saturation, rate limit, before hidden loss) |
| DiagnosticResult | B5 → A2 | evidence_end_t, gen_t, seq, method_ver, class, score, valid, abstain, reason, suspect_ch |
| ControlResult | A2 → log | seq, mode, reason, permission, τ_req, bounds, commands, saturation, exec timestamps |
| EvaluationTruth | Plant → Evaluator only | fault id, aᵢ, bias, τ_ext, true ψ/r/u, NED position, onset |

Serial bench link (PIL) adds framing, version, length, little-endian, CRC, sequence, timestamps, timeout and resync; specified before PIL.

## 5. Firmware layering
`firmware/app/{controller,allocator,a2}`: pure C11 step functions, fixed-size state. `firmware/ports/host`: SIL harness (file/socket I/O). `firmware/ports/stm32`: FreeRTOS tasks, HAL UART, timers. If Nereid's VehicleMode is reused, A2 integrates through its single permission path.

## 6. AI/ML lifecycle integration
Iterative loop: data spec → generate (MIL) → features → train → calibrate → select thresholds (dev groups) → freeze artefact (`ml/artefacts/<version>/`: class order, scaler, weights, calibration, thresholds) → replay check → closed-loop MIL → C export + parity (SIL) → PIL. Any change to features or data definition bumps the version and re-enters at "generate".
