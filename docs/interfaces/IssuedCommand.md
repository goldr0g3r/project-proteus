# IssuedCommand v0
**Producer:** A2 (final command owner). **Consumers:** plant (applies hidden loss), healthy predictor, diagnostic front-end, log. **Rate:** every control tick.

| field | type | unit | meaning / rule |
|---|---|---|---|
| version | uint8 | – | 0 |
| seq | uint32 | – | producer sequence |
| t | float64 / tick | s | tick at which the command takes effect (zero-order hold until the next) |
| u_port, u_stbd | float | N | final thrust commands **after** policy, allocation, dither, saturation and rate limit, **before** any hidden loss. Always within [−f_max_rev, f_max_fwd] (SR-CTL-02) |
| dither_port, dither_stbd | float | N | dither component included in u (0 when off); equal on both thrusters (common mode, D-018) |
| mode | uint8 Mode | – | A2 mode that produced the command |
| valid | bool | – | false only for the configured safe output in DISARMED / INHIBIT / FALLBACK |

Rule: the predictor and B5 use these values, i.e. what was **commanded**, never what the plant delivered. The plant's delivered force lives only in EvaluationTruth.

| version | date | change |
|---|---|---|
| 0 | 2026-12-19 | first contract |
