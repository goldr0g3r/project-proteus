# System Requirements Specification
Version 0.2 · 18 Dec 2026 (D-014…D-021 applied; new IDs appended, none renumbered) · Values marked TBD are frozen before final evaluation (VERIFICATION_VALIDATION_PLAN §Freeze).

Conventions: "shall" = mandatory. Verification method: T test, A analysis, I inspection, D demonstration. Stage where first verified: MIL / UNIT / SIL / PIL / BENCH. Origin = context brief §12 starter IDs R01–R08 where applicable.

## Plant and simulation (SR-PLT)
| ID | Requirement | Ver. | Stage |
|---|---|---|---|
| SR-PLT-01 | The plant shall implement ψ̇ = r; J_eff·ṙ = Σ bᵢaᵢfᵢ + τ_ext − D₁r − D₂\|r\|r; m_u·u̇ = Σ aᵢfᵢ − X_u·u − X_uu\|u\|u; ṅ = u·cos ψ, ė = u·sin ψ; Tᵢḟᵢ = Fᵢ(uᵢ) − fᵢ, with SI units (G2, D-014). | A, T | MIL |
| SR-PLT-02 | A single positive command on each thruster shall produce the yaw and surge directions predicted by the signed geometry sketch. | T | MIL |
| SR-PLT-03 | All parameters shall load from `config/params/`; truth and nominal sets shall be separate. | I, T | MIL |
| SR-PLT-04 | Changing plant truth parameters shall not change healthy-predictor parameters. | T | MIL |
| SR-PLT-05 | Reported results shall not change beyond TBD tolerance when the integration step is halved. | T | MIL |
| SR-PLT-06 | Exogenous disturbances and noise shall be pre-generated per seed so all policies see identical histories. | T | MIL |

## Control and allocation (SR-CTL)
| ID | Requirement | Ver. | Stage |
|---|---|---|---|
| SR-CTL-01 | Heading error shall be wrapped to (−π, π]. | T | UNIT |
| SR-CTL-02 | Every issued command shall lie within declared policy bounds for both signs of infeasible demand (R04). | T | UNIT, SIL |
| SR-CTL-03 | Nominal gains shall be identical across all four policies. | I | MIL |
| SR-CTL-04 | The heading controller shall be PID with conditional-integration anti-windup, and the integrator shall be re-initialised for bumpless transfer when the allocator changes (D-015). | T | UNIT, MIL |
| SR-CTL-05 | Outside YAW_PRIORITY, the allocator shall hold commanded net surge force within TBD N of zero; when demand exceeds authority, yaw moment saturates, not the surge constraint (D-014). | T | UNIT, MIL |

## Supervisor A2 (SR-SUP)
| ID | Requirement | Ver. | Stage |
|---|---|---|---|
| SR-SUP-01 | On INSUFFICIENT_EVIDENCE, no *new* fault-specific reallocation shall be permitted (R01). | T | UNIT |
| SR-SUP-02 | Inhibit shall override any diagnosis, including active recovery, without persistence delay (R02). | T | UNIT, PIL |
| SR-SUP-03 | Evidence older than TBD s shall not keep recovery enabled; behaviour tested just before, at and after timeout (R03). | T | UNIT |
| SR-SUP-04 | A gyro-suspect diagnosis shall never authorize the thruster-loss policy (R05). | T | UNIT, SIL |
| SR-SUP-05 | Fault-aware reallocation shall be permitted only when a valid severity estimate of the suspect thruster exists and the conservative available authority, computed from that estimate's lower bound, covers the required moment direction (D-017). | T, A | UNIT |
| SR-SUP-06 | Every mode transition shall be logged with a reason code. | T | SIL |
| SR-SUP-07 | Mode changes shall use entry/exit persistence and hysteresis to prevent chatter (values TBD). | T | SIL |
| SR-SUP-08 | A control tick shall not block on B5, camera, ROS 2 or Python. | T, A | SIL, PIL |
| SR-SUP-09 | A2 shall enter YAW_PRIORITY (surge constraint released) only when its own rules show zero-surge yaw authority cannot meet the required moment for TBD s; entry and exit shall be logged with a reason code and use hysteresis (D-021). | T | UNIT, SIL |
| SR-SUP-10 | When diagnostic dither is enabled it shall be zero-mean, produce no yaw moment under nominal effectiveness, be identical across all four policies, be suspended while the maneuver gate is active, and be off in DISARMED/INHIBIT and FALLBACK (D-018). | T | UNIT, MIL |

## Diagnosis B5 (SR-DIA)
| ID | Requirement | Ver. | Stage |
|---|---|---|---|
| SR-DIA-01 | Classical and learned methods shall use the same input window and output `DiagnosticResult`. | I | MIL |
| SR-DIA-02 | Online outputs shall be unchanged when future samples or hidden metadata are perturbed (R06). | T | MIL, SIL |
| SR-DIA-03 | Abstention shall carry distinguishable reason codes (invalid input, low score, poor excitation, conflict). | T | UNIT |
| SR-DIA-04 | Invalid vision shall never be encoded as zero measured rate. | T | UNIT |
| SR-DIA-05 | Python and C feature/inference implementations shall agree on fixed vectors within TBD tolerance, with identical decisions (R07). | T | SIL |
| SR-DIA-06 | The healthy predictor shall be measurement-corrected using only issued commands, nominal parameters and measured/estimated yaw rate; its innovation shall be computed before the measurement is incorporated (D-019). | T | MIL |
| SR-DIA-07 | Dither-derived evidence (lock-in amplitude and severity) shall not be produced from windows flagged by the maneuver gate; such windows abstain with reason "poor excitation" (D-018). | T | UNIT, MIL |

## Data and evaluation (SR-DAT)
| ID | Requirement | Ver. | Stage |
|---|---|---|---|
| SR-DAT-01 | Splits shall be by maneuver group, before windowing or fitting. | I, T | MIL |
| SR-DAT-02 | Final test groups shall be untouched until methods and thresholds are frozen (logged freeze commit). | I | MIL |
| SR-DAT-03 | Every result shall trace to a run manifest (commit, param hash, seed, group, split, model version, origin). | I | all |
| SR-DAT-04 | Each stream shall be marked simulated / measured / estimated / injected. | I | all |

## Embedded and integration (SR-EMB)
| ID | Requirement | Ver. | Stage |
|---|---|---|---|
| SR-EMB-01 | The same `firmware/app` source shall build for host and STM32. | I, T | SIL, PIL |
| SR-EMB-02 | In PIL, a changed board decision shall change the next simulated state (R08). | T | PIL |
| SR-EMB-03 | Execution time shall be measured (distribution, p99, max observed, deadline misses) on the stated clock. | T | PIL |

## Vision (SR-VIS), started after EXP-000
| ID | Requirement | Ver. | Stage |
|---|---|---|---|
| SR-VIS-01 | Visual rate shall carry capture time, arrival time, validity and age. | T | BENCH |
| SR-VIS-02 | Turning direction of visual rate shall be verified against a known motion in both directions. | T | BENCH |
| SR-VIS-03 | The visual yaw rate used as B5's cross-check shall be computed without gyro input and compared with the gyro over the same capture interval (D-020). | I, T | MIL, BENCH |

Traceability lives in `docs/traceability.csv` (requirement → test ID → stage → evidence path).
