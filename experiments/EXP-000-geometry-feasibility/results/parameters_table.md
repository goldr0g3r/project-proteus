# EXP-000 parameter table (generated from params_exp000.json by src/run_all.py)

EXP-000 geometry/sensing feasibility only. NOT the production parameter source (config/params/ does not exist yet). Every value here is a placeholder to be replaced by measured/manufacturer data before any reported dissertation result.

| group | name | value | unit | provenance | source / justification | plausible range |
|---|---|---|---|---|---|---|
| thruster | f_max_fwd | 40.0 | N | assumed | order of magnitude for small hobby/observation-class ROV thrusters; not a datasheet value | [20.0, 60.0] |
| thruster | f_max_rev | 30.0 | N | assumed | reverse thrust assumed weaker than forward (propeller asymmetry); magnitude of lower bound | [15.0, 50.0] |
| thruster | tau_lag | 0.1 | s | assumed | first-order force lag placeholder | [0.05, 0.3] |
| geometry | G12_half_width | 0.2 | m | assumed | lateral offset of each parallel thruster (y = -l port, +l starboard), x = 0 | [0.1, 0.3] |
| geometry | G3_x_offset | 0.2 | m | assumed | longitudinal offset of vectored thrusters (front +a, rear -a) | [0.1, 0.3] |
| geometry | G3_y_offset | 0.15 | m | assumed | lateral offset of vectored thrusters (port -b, starboard +b) | [0.08, 0.25] |
| geometry | G3_angle | 45.0 | deg | assumed | vectored mounting angle from body x axis (common X-layout) | [30.0, 60.0] |
| geometry | L_ref | 0.2 | m | assumed | reference length used ONLY to scale moment rows to newtons for rank/condition numbers | [0.2, 0.2] |
| rigid_body | J_eff | 0.35 | kg*m^2 | assumed | yaw inertia including added inertia; small ROV order of magnitude | [0.15, 0.8] |
| rigid_body | D1 | 0.5 | N*m*s/rad | assumed | linear yaw damping | [0.1, 2.0] |
| rigid_body | D2 | 3.0 | N*m*s^2/rad^2 | assumed | quadratic yaw damping, chosen so healthy G1 saturated yaw rate is ~2 rad/s | [1.0, 6.0] |
| rigid_body | m_u | 15.0 | kg | assumed | surge mass including added mass | [8.0, 30.0] |
| rigid_body | Xu | 4.0 | N*s/m | assumed | linear surge damping | [1.0, 15.0] |
| rigid_body | Xuu | 25.0 | N*s^2/m^2 | assumed | quadratic surge damping | [10.0, 60.0] |
| rigid_body | m_v | 20.0 | kg | assumed | sway mass including added mass | [10.0, 40.0] |
| rigid_body | Yv | 6.0 | N*s/m | assumed | linear sway damping | [1.0, 20.0] |
| rigid_body | Yvv | 40.0 | N*s^2/m^2 | assumed | quadratic sway damping | [15.0, 90.0] |
| controller | omega_n | 4.0 | rad/s | assumed | design closed-loop natural frequency for heading loop; below thruster-lag pole 1/tau_lag = 10 rad/s. 2 rad/s run as sensitivity case | [2.0, 5.0] |
| controller | zeta | 0.8 | - | assumed | design damping ratio | [0.6, 1.0] |
| controller | Kp | 5.6 | N*m/rad | calculated | J_eff*omega_n^2 | [1.4, 8.75] |
| controller | Kd | 1.74 | N*m*s/rad | calculated | 2*zeta*omega_n*J_eff - D1 | [0.62, 2.3] |
| controller | Ki | 4.48 | N*m/(rad*s) | calculated | Kp*omega_i with omega_i = 0.2*omega_n = 0.8 rad/s (integral corner well below omega_n) | [0.56, 7.0] |
| controller | f_ctrl | 100.0 | Hz | assumed | control tick; must be an integer multiple of the 20 Hz diagnostic rate | [40.0, 200.0] |
| controller | ref_omega | 1.0 | rad/s | assumed | 2nd-order reference prefilter bandwidth (critically damped) | [0.5, 2.0] |
| controller | w_constraint | 1000.0 | - | assumed | allocator priority weight on constrained axes (surge/sway) relative to yaw (moment row scaled by L_ref) | [100.0, 10000.0] |
| simulation | dt | 0.005 | s | assumed | fixed-step RK4 integration step; halved in a test | [0.001, 0.01] |
| simulation | t_end | 60.0 | s | assumed | scenario length | [60.0, 60.0] |
| sensors | gyro_bias_step | 0.01 | rad/s | assumed | uncalibrated MEMS turn-on / thermal bias order of magnitude (0.57 deg/s); injected | [0.001, 0.03] |
| sensors | gyro_noise_sd | 0.002 | rad/s | assumed | white noise per sample at 100 Hz | [0.0005, 0.01] |
| sensors | f_gyro | 100.0 | Hz | assumed | IMU sample rate | [50.0, 1000.0] |
| sensors | f_cam | 10.0 | Hz | assumed | camera processing rate | [5.0, 30.0] |
| sensors | cam_delay | 0.1 | s | assumed | exposure-to-availability latency | [0.03, 0.3] |
| sensors | cam_rate_noise_sd | 0.02 | rad/s | assumed | camera-only yaw-rate estimate noise | [0.005, 0.05] |
| sensors | cam_head_noise_sd | 0.01 | rad | assumed | target-referenced heading noise (~0.6 deg) | [0.002, 0.03] |
| sensors | cam_hfov | 80.0 | deg | assumed | horizontal field of view | [60.0, 110.0] |
| sensors | target_margin | 10.0 | deg | assumed | target must lie this far inside the FOV edge to be accepted | [5.0, 20.0] |
| loss_levels | loss_levels | [0.0, 0.1, 0.3, 0.4, 0.5, 0.7, 1.0] | - | assumed | user-requested effectiveness losses; a = 1 - loss | [0.0, 1.0] |
| load_fractions | load_fractions | [0.0, 0.25, 0.5, 0.75] | - | assumed | constant external yaw moment as fraction of each geometry's healthy constrained yaw authority | [0.0, 0.9] |
