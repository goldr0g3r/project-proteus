# Interface contracts v0

These are the field-level contracts between components (`docs/SYSTEM_ARCHITECTURE.md` §4 lists who talks to whom). One file per interface; this README holds the shared conventions and enumerations. Version: v0 · 19 Dec 2026. Any change bumps the interface's `version` field and is logged in the file's change table.

## Conventions (apply to every interface)
| topic | rule | why |
|---|---|---|
| Units | SI only: s, rad, rad/s, N, N·m, m, m/s. Heading wrapped to (−π, π] wherever it is *consumed* (SR-CTL-01); the plant's ψ is continuous. | One unit system end to end; no hidden degree conversions. |
| Frames | BODY x forward, y starboard, z down; NED for position. Positive yaw = nose to starboard. | Matches the signed geometry (SR-PLT-02). |
| Time | `t` = logical simulation time [s] at the producing tick, float64 on PC. On the board, the same instant is a `tick` counter (uint32, period 1/f_ctrl) so lockstep PIL never subtracts unsynchronised clocks. | Brief §10: don't subtract timestamps from different clocks. |
| Sequence | `seq` uint32, +1 per message from that producer, wraps at 2³²; consumers compare with modular arithmetic. | Detects duplicates, loss and reordering. |
| Validity | Every measured or estimated value has its own `*_valid` bool. When `valid` is false, the value is NaN on PC and must not be read by C consumers (check the flag first). **An invalid value is never 0** (SR-DIA-04). | 0 rad/s is a legitimate rate; it can't also mean "missing". |
| Age | `*_age` [s] = consumer time − capture time of the sample. Capture time, not arrival time, is the measurement's time (D-020). | Late camera frames must be compared with the gyro over the same interval. |
| Numeric type in C | `float` (32-bit) for signals, `uint32_t` for seq/tick, `uint8_t` for enums and flags. Proposed with D-012 (still Proposed); PC uses float64 and parity is checked within a declared tolerance (SR-DIA-05). | STM32F4 has a single-precision FPU. |
| Truth isolation | `EvaluationTruth` is the only interface carrying hidden state. No online component subscribes to it (AGENTS.md §2 causality). | The experiment must not become artificially easy. |

## Shared enumerations (uint8 in C)
**DiagClass** (B5 physical-class hypothesis): `0 HEALTHY`, `1 THRUSTER_LOSS`, `2 GYRO_BIAS`.

**DiagDecision** (what B5 outputs): `0 HEALTHY`, `1 THRUSTER_LOSS`, `2 GYRO_BIAS`, `3 INSUFFICIENT_EVIDENCE`. INSUFFICIENT_EVIDENCE is a decision, never a training label (brief §8.1).

**AbstainReason** (SR-DIA-03, SR-DIA-07): `0 NONE`, `1 INVALID_INPUT`, `2 LOW_SCORE`, `3 POOR_EXCITATION` (includes maneuver-gated windows), `4 CONFLICT`, `5 WARMUP`.

**Channel** (suspect thruster): `0 PORT`, `1 STBD`, `255 NONE`.

**Mode** (A2, ConOps §3): `0 DISARMED`, `1 INHIBIT`, `2 NOMINAL`, `3 RECOVERY_REALLOC`, `4 DEGRADED_LIMITED`, `5 YAW_PRIORITY`, `6 FALLBACK`. ConOps lists DISARMED / INHIBIT in one row; they are separate codes here because their rearm rules differ, with the same meaning.

**ModeReason** (SR-SUP-06): `0 NONE`, `1 OPERATOR_INHIBIT`, `2 DISARMED`, `3 FEEDBACK_INVALID`, `4 FEEDBACK_STALE`, `5 DIAG_STALE`, `6 DIAG_INSUFFICIENT`, `7 GYRO_SUSPECT`, `8 LOSS_CONFIRMED`, `9 AUTHORITY_INSUFFICIENT`, `10 SEVERITY_INVALID`, `11 YAW_PRIORITY_ENTRY`, `12 RELEASE_HEALTHY`, `13 PERSISTENCE_PENDING`.

## Files
| interface | producer → consumer |
|---|---|
| [MeasurementFrame](MeasurementFrame.md) | Sensors / estimator → controller, A2, predictor, B5 |
| [IssuedCommand](IssuedCommand.md) | A2 → plant, predictor, B5 |
| [DiagnosticWindow](DiagnosticWindow.md) | feature front-end → B5 (classical and learned) |
| [DiagnosticResult](DiagnosticResult.md) | B5 → A2 |
| [SeverityEstimate](SeverityEstimate.md) | severity estimator → A2 |
| [ControlResult](ControlResult.md) | A2 → log |
| [EvaluationTruth](EvaluationTruth.md) | plant → evaluator only |

Not yet specified: the serial PIL framing (framing, version, length, byte order, CRC, resync; required before PIL) and the operator-flags message.
