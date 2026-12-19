# MeasurementFrame v0
**Producer:** sensor models + heading estimator (MIL), sensor adapters (bench). **Consumers:** heading controller, A2, healthy predictor, diagnostic front-end. **Rate:** every control tick (f_ctrl = 100 Hz, `config/params/nominal_g2.json`); camera fields update at f_cam and are held with growing age between frames.

| field | type | unit | meaning / rule |
|---|---|---|---|
| version | uint8 | – | interface version, 0 |
| seq | uint32 | – | producer sequence |
| t | float64 / tick | s | tick time of this frame |
| psi_est, psi_est_valid | float, bool | rad | heading estimate (gyro + target-heading filter, D-020), wrapped (−π, π]. Invalid if the filter is uninitialised or its uncertainty exceeds TBD |
| bias_est | float | rad/s | estimator's current gyro-bias estimate (for logging and B5 features; not a truth value) |
| r_gyro, r_gyro_valid | float, bool | rad/s | measured gyro yaw rate (raw, bias not removed) |
| r_vis, r_vis_valid | float, bool | rad/s | camera-only yaw rate, computed **without gyro input** (SR-VIS-03) |
| r_vis_capture_t, r_vis_age | float, float | s | capture time of the newest camera interval; age = t − capture time |
| psi_vis, psi_vis_valid | float, bool | rad | camera heading relative to the stationary target; invalid when the target is outside FOV − margin |
| psi_vis_capture_t, psi_vis_age | float, float | s | as above |
| psi_ref | float | rad | heading reference after the prefilter |
| psi_ref_rate | float | rad/s | prefilter rate, used by the dither maneuver gate (D-018) |

Rules: a held camera value is the *same* observation, not a new one (age keeps growing); consumers must not count it twice. Gyro bias is never removed upstream of B5 using truth.

| version | date | change |
|---|---|---|
| 0 | 2026-12-19 | first contract (from SYSTEM_ARCHITECTURE §4 v0.2) |
