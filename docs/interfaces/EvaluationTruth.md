# EvaluationTruth v0
**Producer:** simulated plant and fault injector. **Consumer:** offline evaluator **only**. No online component may subscribe, import or read it (AGENTS.md §2; checked by the truth-isolation test in `tests/params/test_params.py`).

| field | type | unit | meaning |
|---|---|---|---|
| t | float64 | s | plant time |
| psi_true, r_true | float64 | rad, rad/s | true heading (continuous) and yaw rate |
| u_true, n_true, e_true | float64 | m/s, m, m | surge speed and NED position (D-016 translation metrics) |
| a_port, a_stbd | float64 | – | hidden effectiveness |
| fe_port, fe_stbd | float64 | N | delivered force after lag and loss |
| gyro_bias | float64 | rad/s | injected bias |
| tau_ext | float64 | N·m | external yaw moment |
| fault_id | uint8 | – | 0 none, 1 thruster loss, 2 gyro bias |
| fault_channel | uint8 Channel | – | thruster for fault_id 1 |
| onset_t | float64 | s | fault onset (NaN if none) |
| episode_id, group_id, seed | string, string, uint32 | – | identifiers for splits (SR-DAT-01) |

| version | date | change |
|---|---|---|
| 0 | 2026-12-19 | first contract |
