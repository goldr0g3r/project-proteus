# ControlResult v0
**Producer:** A2. **Consumer:** log and evaluator (never fed back into online code). **Rate:** every control tick.

| field | type | unit | meaning / rule |
|---|---|---|---|
| version, seq, t | uint8, uint32, float64 / tick | –, –, s | as above |
| mode | uint8 Mode | – | mode after this tick's transition |
| mode_reason | uint8 ModeReason | – | why this mode (logged on every transition, SR-SUP-06) |
| permission_realloc | bool | – | fault-specific reallocation permitted this tick |
| tau_req | float | N·m | yaw moment requested by the PID |
| tau_avail_pos, tau_avail_neg | float | N·m | conservative available yaw authority in each direction under the active constraints |
| surge_constraint_on | bool | – | false only in YAW_PRIORITY (D-021) |
| u_port, u_stbd | float | N | issued commands (copy of IssuedCommand) |
| sat_port, sat_stbd | bool | – | command hit a bound |
| diag_seq_used, sev_seq_used | uint32 | – | which DiagnosticResult and SeverityEstimate this tick used (0 = none) |
| exec_start, exec_end | uint32 | µs (board) or ns (host) | execution timestamps on the executing processor's monotonic clock (SR-EMB-03). Never subtracted from another clock |

| version | date | change |
|---|---|---|
| 0 | 2026-12-19 | first contract |
