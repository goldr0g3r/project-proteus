# DiagnosticWindow v0
**Producer:** diagnostic front-end (decimates control-rate data to f_diag). **Consumers:** classical and learned B5 (identical input, SR-DIA-01). **Rate:** f_diag = 20 Hz; window = 40 most recent eligible samples = 2 s (A-07).

Raw window: 40 × (m + 4) with m = 2 command channels (G2) → **40 × 6**, oldest row first.

| column | unit | meaning |
|---|---|---|
| u_port | N | IssuedCommand.u_port at the sample tick |
| u_stbd | N | IssuedCommand.u_stbd |
| r_gyro | rad/s | MeasurementFrame.r_gyro |
| r_pred | rad/s | healthy predictor output for the same interval: measurement-corrected, innovation computed before the measurement is used (D-019, SR-DIA-06) |
| r_vis | rad/s | camera rate aligned by capture time; NaN when invalid |
| vis_valid | 0/1 | validity of that aligned camera sample |

Side fields: `evidence_end_t` (s, time of the newest row), `seq`, `vis_age` per row, `gate` per row (1 = maneuver gate active, D-018), `lockin` and `lockin_valid` (rad/s, dither lock-in amplitude over the window; invalid if dither off or any row gated, SR-DIA-07).

Feature definitions (8 features, covariance divisor, minimum valid samples, warm-up, placeholders for missing vision) belong in the versioned feature spec, not here. EXP-000 found features 7 and 8 exactly anti-correlated under passive commands (corr −1.000); the feature spec must address this before training.

| version | date | change |
|---|---|---|
| 0 | 2026-12-19 | first contract (brief §8.2, plus gate and lock-in side fields) |
