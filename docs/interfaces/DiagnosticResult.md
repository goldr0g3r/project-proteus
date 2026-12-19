# DiagnosticResult v0
**Producer:** B5, classical or learned; the same contract for both (SR-DIA-01). **Consumer:** A2 only. **Rate:** up to f_diag; A2 reuses the last result until it expires (SR-SUP-03).

| field | type | unit | meaning / rule |
|---|---|---|---|
| version | uint8 | – | 0 |
| seq | uint32 | – | B5 sequence |
| evidence_end_t | float64 / tick | s | time of the newest sample used. **Freshness is judged from this**, never from arrival, so a repeated packet can't look fresh (brief §7.3) |
| gen_t | float64 / tick | s | time the result was produced |
| method_id | uint8 | – | 0 classical rules, 1 logistic regression; + `method_ver` uint16 artefact version (`ml/artefacts/<ver>/`) |
| decision | uint8 DiagDecision | – | HEALTHY / THRUSTER_LOSS / GYRO_BIAS / INSUFFICIENT_EVIDENCE |
| score | float | – | rules: margin of the deciding rule, normalised to [0, 1]; learned: calibrated probability of `decision`. Semantics differ by method and are not compared across methods |
| valid | bool | – | false if inputs were invalid (then decision = INSUFFICIENT_EVIDENCE, reason = INVALID_INPUT) |
| reason | uint8 AbstainReason | – | NONE unless decision is INSUFFICIENT_EVIDENCE |
| suspect_ch | uint8 Channel | – | PORT / STBD for THRUSTER_LOSS, else NONE. With passive commands the channel is not identifiable (EXP-000); it comes from the dither lock-in sign |

Rules: a result never commands propulsion; A2 decides (AGENTS.md §2). GYRO_BIAS can never authorise the thruster-loss policy (SR-SUP-04).

| version | date | change |
|---|---|---|
| 0 | 2026-12-19 | first contract |
