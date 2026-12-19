# SeverityEstimate v0
**Producer:** classical severity estimator (D-017). **Consumer:** A2 (SR-SUP-05). **Rate:** f_diag, only from ungated windows with dither on.

| field | type | unit | meaning / rule |
|---|---|---|---|
| version | uint8 | – | 0 |
| seq | uint32 | – | producer sequence |
| evidence_end_t, gen_t | float64 / tick | s | as DiagnosticResult |
| suspect_ch | uint8 Channel | – | thruster the estimate refers to |
| a_hat | float | – | estimated effectiveness in [0, 1] |
| a_lower | float | – | conservative lower bound (TBD confidence level) used by A2 to compute available authority |
| valid | bool | – | false when dither is off, the window was gated, or the estimate is out of calibration range |
| reason | uint8 AbstainReason | – | why invalid |

Intuition: dither is common-mode, so a healthy vehicle shows no yaw at the dither frequency. A weak thruster leaves an imbalance of about A·(1 − a)·l at that frequency, so the yaw-rate lock-in amplitude grows with (1 − a); its sign names the thruster (A-12 assumes the mapping is usable; it must be calibrated on development groups).

| version | date | change |
|---|---|---|
| 0 | 2026-12-19 | first contract |
