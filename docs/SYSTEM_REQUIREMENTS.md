# System Requirements Specification
Version 0.1 · 17 Dec 2026 · Values marked TBD are frozen before final evaluation (VERIFICATION_VALIDATION_PLAN §Freeze).

Conventions: "shall" = mandatory. Verification method: T test, A analysis, I inspection, D demonstration. Stage where first verified: MIL / UNIT / SIL / PIL / BENCH. Origin = context brief §12 starter IDs R01–R08 where applicable.

## Plant and simulation (SR-PLT)
| ID | Requirement | Ver. | Stage |
|---|---|---|---|
| SR-PLT-01 | The plant shall implement ψ̇ = r; J_eff·ṙ = Σ bᵢaᵢfᵢ + τ_ext − D₁r − D₂\|r\|r; Tᵢḟᵢ = Fᵢ(uᵢ) − fᵢ, with SI units. | A, T | MIL |
| SR-PLT-02 | A single positive command on each thruster shall produce the yaw direction predicted by the signed geometry sketch. | T | MIL |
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

## Supervisor A2 (SR-SUP)
| ID | Requirement | Ver. | Stage |
|---|---|---|---|
| SR-SUP-01 | On INSUFFICIENT_EVIDENCE, no *new* fault-specific reallocation shall be permitted (R01). | T | UNIT |
| SR-SUP-02 | Inhibit shall override any diagnosis, including active recovery, without persistence delay (R02). | T | UNIT, PIL |
| SR-SUP-03 | Evidence older than TBD s shall not keep recovery enabled; behaviour tested just before, at and after timeout (R03). | T | UNIT |
| SR-SUP-04 | A gyro-suspect diagnosis shall never authorize the thruster-loss policy (R05). | T | UNIT, SIL |
| SR-SUP-05 | Reallocation shall be permitted only when conservative available authority covers the required moment direction. | T, A | UNIT |
| SR-SUP-06 | Every mode transition shall be logged with a reason code. | T | SIL |
| SR-SUP-07 | Mode changes shall use entry/exit persistence and hysteresis to prevent chatter (values TBD). | T | SIL |
| SR-SUP-08 | A control tick shall not block on B5, camera, ROS 2 or Python. | T, A | SIL, PIL |

## Diagnosis B5 (SR-DIA)
| ID | Requirement | Ver. | Stage |
|---|---|---|---|
| SR-DIA-01 | Classical and learned methods shall use the same input window and output `DiagnosticResult`. | I | MIL |
| SR-DIA-02 | Online outputs shall be unchanged when future samples or hidden metadata are perturbed (R06). | T | MIL, SIL |
| SR-DIA-03 | Abstention shall carry distinguishable reason codes (invalid input, low score, poor excitation, conflict). | T | UNIT |
| SR-DIA-04 | Invalid vision shall never be encoded as zero measured rate. | T | UNIT |
| SR-DIA-05 | Python and C feature/inference implementations shall agree on fixed vectors within TBD tolerance, with identical decisions (R07). | T | SIL |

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

Traceability lives in `docs/traceability.csv` (requirement → test ID → stage → evidence path).
