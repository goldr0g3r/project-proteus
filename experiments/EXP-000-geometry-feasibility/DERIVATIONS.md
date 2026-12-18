# EXP-000 derivations: the maths behind the geometry and sensing study

Written for viva defence. Each topic follows the same pattern:
**intuition → small worked example → equation (SI units, assumptions) → where it is implemented → the test that catches the likely mistake.**
All numbers come from `params_exp000.json` (assumed values) and were computed with the scripts in `src/`, not by hand.

> **Predict before reading.** For each section heading, guess the answer first. Example for §5: *with two thrusters, one at 50 % effectiveness, can a smarter allocator give more yaw moment than the ordinary one if the controller is allowed to ask for as much as it wants?*

---

## 1. Frames and the sign of a yaw moment

**Intuition.** Push the left (port) side of a boat forward and the bow swings right (to starboard).

**Convention.** BODY axes are x forward, y starboard, z down. A moment about +z is positive, and +z points *down*, so a positive yaw moment turns the nose to starboard. Heading ψ (rad) is measured in NED, also positive to starboard.

**Equation.** A force of magnitude f (N) along unit direction d = (dₓ, d_y), applied at position r = (x, y) m, gives a yaw moment equal to the z-component of r × (f·d):

    N = f · (x·d_y − y·d_x)          [N·m]

**Worked example.** Port thruster at (x, y) = (0, −0.2) m, pointing forward d = (1, 0):
N/f = 0·0 − (−0.2)·1 = +0.2 m. A positive (forward) port force gives positive yaw, so the nose goes to starboard. This matches the intuition above.

**Implemented in:** `src/geometry.py::column`.
**Test:** `tests/test_geometry_allocation.py::test_sign_port_thrust_turns_nose_to_starboard` and `tests/test_dynamics_sensing.py::test_positive_moment_turns_nose_to_starboard`. A mirrored y or a z-up habit from another field would fail both.

---

## 2. The allocation matrix B

**Intuition.** Each thruster has a fixed "recipe": one newton of its thrust produces some surge force, some sway force and some yaw moment. Stack the recipes as columns and you get B.

**Equation.** For n thrusters with forces f ∈ ℝⁿ (N), effectiveness multipliers a ∈ [0, 1]ⁿ, and planar wrench τ = [X, Y, N]ᵀ (N, N, N·m):

    τ = B · diag(a) · f,       B[:, i] = [d_x,i ,  d_y,i ,  x_i d_y,i − y_i d_x,i]ᵀ

Assumptions: forces act at fixed points along fixed directions. There is no thruster–thruster or thruster–hull interaction, and no speed dependence. The loss multiplies the *lagged* force (assumption A-03).

**The three geometries** (numbers from `results/static_matrices.md`):

| | thrusters | B (rows X, Y, N) |
|---|---|---|
| G1, G2 | port (0, −0.2), stbd (0, +0.2), both pointing forward | `[[1, 1], [0, 0], [+0.2, −0.2]]` |
| G3 | FP (+0.2, −0.15) at +45°, FS (+0.2, +0.15) at −45°, RP (−0.2, −0.15) at −45°, RS (−0.2, +0.15) at +45° | `[[.707, .707, .707, .707], [.707, −.707, −.707, .707], [+.247, −.247, +.247, −.247]]` |

**G3 worked example.** For the front-port thruster, x = 0.2, y = −0.15 and d = (cos 45°, sin 45°), so N/f = 0.2·0.707 − (−0.15)·0.707 = (0.2 + 0.15)·0.707 = 0.247 m. All four lines of action are the same distance from the origin. That is why every yaw entry has magnitude 0.247.

**G1 and G2 use the same hardware and the same B.** The only difference is the requirement placed on the allocator: G1 ignores surge, while G2 must hold net surge at zero (turn in place). The "geometry choice" is therefore partly a **mission-requirement choice**.

**Test:** `test_g3_columns_equal_arm_and_null_vector`.

---

## 3. Rank, redundancy, null space and conditioning

**Intuition.**
- **Rank:** how many independent things the thrusters can control.
- **Redundancy:** how many thrusters are spare after that.
- **Null space:** the thrust patterns that cancel out completely. They are useful for redistributing effort, and (§10) for probing a fault without disturbing the vehicle.

**Definitions.** Let B_c be the rows the allocator must control (constrained axes plus yaw). Then:
- rank(B_c) = number of independently controllable axes;
- redundancy = n − rank(B_c);
- null space = {v : B_c v = 0}.

| | rows controlled | rank | n | redundancy | null space |
|---|---|---|---|---|---|
| G1 | N | 1 | 2 | 1 | (1, 1): pure surge, free because surge is ignored |
| G2 | X, N | 2 | 2 | 0 | none |
| G3 | X, Y, N | 3 | 4 | 1 | (1, 1, −1, −1): front pair pushes forward, rear pair pushes back |

**Conditioning, and a trap to name in the viva.** The condition number σ_max/σ_min measures how unevenly the matrix amplifies different directions: large means some wrenches need huge thrust. B mixes newtons and newton-metres, so **its singular values depend on the unit choice**: changing metres to millimetres changes cond(B). I divide the moment row by L_ref = 0.2 m so that every row is in newtons. G3 then has singular values (2.47, 1.41, 1.41) and cond = 1.75. Rank does not depend on this scaling; the condition number does.

**Test:** `test_rank_independent_of_scaling_but_condition_is_not`.

---

## 4. Post-fault rank and remaining authority

**Intuition.** A weak thruster shrinks its column. A dead thruster deletes it. Deleting a column can remove a controllable direction (rank drops) or only shrink the reachable set (rank kept).

**Equation.** The post-fault matrix is B diag(a). The *static authority* is the largest yaw moment reachable within the force bounds L ≤ f ≤ U while the constrained axes stay exactly zero. This is a linear programme:

    N_max(a) = max_f (B diag(a) f)_N    s.t.  (B diag(a) f)_c = 0,   L ≤ f ≤ U

Here U = +40 N (forward) and L = −30 N (reverse). Both are assumed; reverse is weaker. It is "static" because it ignores lag, rate limits and time.

**Closed forms (used as test oracles).** With port effectiveness a and arm ℓ = 0.2 m:
- G1: N_max = ℓ(aU − L) and N_min = ℓ(aL − U).
- G2: holding a·f_p + f_s = 0 gives N = 2ℓ·a·f_p, so N_max = 2ℓ·min(aU, −L) and N_min = −2ℓ·min(−aL, U).

**Worked example (G2, 10 % loss, +N).** 2·0.2·min(0.9·40, 30) = 0.4·30 = 12 N·m. That equals the healthy value: a 10 % loss on the *forward* side costs nothing in +N, because the starboard thruster's *reverse* limit (30 N) binds first. Asymmetric thrust limits make the two yaw directions behave differently. This is why every table reports both signs (item 9).

**Results** (`results/static_summary.md`, `fig_authority_vs_loss.png`):

| loss | G1 +N / −N | G2 +N / −N | G3 +N / −N (X = Y = 0 held) |
|---|---|---|---|
| 0 % | 14.0 / 14.0 | 12.0 / 12.0 | 29.7 / 29.7 |
| 50 % | 10.0 / 11.0 | 8.0 / 6.0 | 24.8 / 22.3 |
| 100 % | 6.0 / 8.0 (rank kept: 1) | **0 / 0 (rank 2 → 1)** | 14.9 / 14.9 (rank 3 kept) |

At 100 % loss G2 loses a controllable direction. With only the starboard thruster, X = 0 forces f_s = 0, so no yaw is possible. G3 keeps rank 3 (determinant of any 3 columns ≠ 0) but keeps only half its yaw authority, because the remaining three thrusters must also cancel each other's surge and sway.

**More thrusters is not automatically more tolerant.** G3 at 100 % loss keeps 50 % of its authority. G1 keeps 43–57 %, but only by giving up surge control. G3 also needs four channels, a 3-DOF model and a small optimiser (§13).

**Tests:** `test_g1_envelope_closed_form`, `test_g2_envelope_closed_form`, `test_g3_single_fault_symmetry`.

---

## 5. Nominal versus fault-aware allocation

**Intuition.** The allocator turns "I want this wrench" into thruster forces. A *nominal* allocator assumes every thruster is healthy. A *fault-aware* one uses a belief â about effectiveness. Both are the same algorithm; only â differs.

**Algorithm** (bounded least squares with priority weights; implemented in `allocation.py::allocate`):

    min_f  ‖W (B diag(â) f − τ_d)‖² + λ‖f‖²     s.t.  L ≤ f ≤ U

W gives weight 1000 to constrained rows, 1/L_ref to the yaw row and 0 to free rows. λ = 10⁻⁶ makes the solution unique.

**What the allocator believes versus what happens.** The allocator believes it produces τ_b = B diag(â) f. The plant produces τ = B diag(a) f. So:

    τ − τ_b = B · diag(a − â) · f            [N, N, N·m]

This single line explains every unintended force in the study.

**Worked example (G2, port at 50 %, nominal â = 1).** The controller wants N = 6 N·m. The nominal allocator sends f = (+15, −15) N, which it believes gives X = 0 and N = 6. The plant gives N = 0.2(0.5·15 + 15) = 4.5 N·m and X = 0.5·15 − 15 = **−7.5 N of surge nobody asked for**. The PID integrator then raises the demand to 8 N·m: f = (20, −20), N = 6.0 N·m and X = −10 N. The fault-aware allocator (â = 0.5) instead sends f = (30, −15): N = 6 N·m and X = 0.

**Why nominal allocation plus feedback recovers yaw but not surge.** The heading loop measures yaw, so an integrator keeps raising the yaw demand until the yaw error is zero, as long as authority remains. Surge and sway are **not under feedback**: there is no DVL, no position fix and no surge velocity estimate (assumption C-05). Unintended translation is therefore never corrected. Only an allocator that knows about the fault can avoid it. This is the main structural finding of EXP-000.

**G1 corollary (the earlier concern, now proven).** In G1 nothing is constrained. The nominal allocator driven to saturation sends f_p → U and f_s → L, which reaches exactly ℓ(aU − L), the fault-aware envelope. So the static authority is identical (`static_summary.md`: NOM max yaw = FA max yaw at every loss). The fault-aware allocator only redistributes effort, and that *increases* surge (in G1 at 50 % loss and 50 % load, 20.4 vs 11.6 N rms).

**Tests:** `test_lut_matches_direct_allocation`, `test_allocator_respects_bounds_both_signs`, `test_fault_aware_equals_nominal_when_no_loss`.

---

## 6. The smallest dynamic model, and its limits

    ψ̇ = r
    J ṙ = N + τ_ext − D₁ r − D₂ |r| r                 J = 0.35 kg·m², D₁ = 0.5 N·m·s/rad, D₂ = 3 N·m·s²/rad²
    m_u u̇ = X − X_u u − X_uu |u| u ;   m_v v̇ = Y − Y_v v − Y_vv |v| v
    ẋ = u cos ψ − v sin ψ ;  ẏ = u sin ψ + v cos ψ         (NED drift)
    T ḟ_i = f_cmd,i − f_i                               T = 0.1 s

**Why this model.** It is the smallest model that can show both outcomes the research question needs: heading recovery, and the translation caused by an allocation decision.

**What it leaves out (say this in the viva).**
- Coriolis, centripetal and Munk coupling. Terms such as m_u·u·r reach about 7 N at 0.5 m/s and 1 rad/s, so drift *paths* are indicative only.
- Currents as relative velocity.
- Time-varying loads.
- Thruster speed dependence.

Yaw results are the meaningful output. Drift numbers only indicate the *size* of the unintended motion. RK4 integration uses dt = 5 ms; halving it changes the metrics by under 2 % (`test_step_halving_changes_metrics_little`).

**Controller.** Heading PID on the wrapped error e = atan2(sin(ψ_r − ψ), cos(ψ_r − ψ)):
- Gains Kp = J ω_n², Kd = 2ζω_n J − D₁ and Ki = 0.2 ω_n Kp, with ω_n = 4 rad/s and ζ = 0.8. This gives Kp = 5.6 N·m/rad, Kd = 1.74 N·m·s/rad and Ki = 4.48 N·m/(rad·s).
- Anti-windup by conditional integration: the integrator freezes when the allocator reports saturation in the same direction as the error.
- ω_n = 2 rad/s is rerun as a sensitivity case.

**Why PID and not PD.** With a constant load τ_ext, a PD loop settles where Kp·e = −τ_ext. At 50 % load (7 N·m on G1), that means e = 7/5.6 = 1.25 rad = 72°. Every NOM-PD row in `closed_loop_summary.md` confirms this. Comparing against PD would be a weakened baseline, which the brief forbids. The brief already says "add integral action only if steady-load error warrants it". The evidence says it does.

**Initial condition.** Each episode starts trimmed: integrator = −τ_ext/Ki and thrusters at the trim command. This is a simulation initial condition ("the vehicle had settled"), not information given to online code. Scoring starts at fault onset (15 s).

---

## 7. Bumpless transfer at the allocator switch

**Intuition.** After the fault, the integrator "learned" to ask for extra moment to make up for the weak thruster. When the fault-aware allocator takes over and restores the full moment, that stored extra demand over-drives the vehicle. Without a correction this caused a −17° overshoot (`fig_closed_loop_traces_loss50.png`, first run).

**Equation.** At the switch, keep the moment the supervisor *believes* is produced unchanged. Using the previous issued command f_prev and the belief â:

    N_believed = (B diag(â) f_prev)_N ,     integ ← integ + (N_believed − τ_d,prev) / Ki

This uses only â and issued commands, so it is causal. Implemented in `dynamics.py`, applied identically to every switching arm. In G3 with 50 % loss and 50 % load, it brings fault-aware heading RMSE from 4.77° to 4.10° (nominal: 4.42°). The same transition rule will be needed in A2 (SR-SUP-07, persistence and hysteresis).

---

## 8. Graceful degradation is a priority decision, and A2 owns it

When the constrained authority is too small (G2 at ≥70 % loss, G3 at 100 % loss under 50 % load), a strict fault-aware allocator holds X = Y = 0 and **loses heading** (G2 at 100 %: RMSE 101°). The nominal allocator keeps heading by silently giving up translation. Both are choices of which axis to sacrifice.

The defensible design makes this **an explicit A2 mode**. Example: "DEGRADED_YAW_PRIORITY: surge constraint released, logged, operator informed". The study shows it as `FA-relax`. In G2 at 100 % loss and 25 % load, `FA-relax` keeps heading at 5.0° RMSE, while strict fault-aware allocation spins (101°). This matches ConOps OS-4 and the brief's priority 5 ("limit demand or enter the declared reduced mode").

---

## 9. Closed-loop answer to the central question

"Does a conventional feedback controller with nominal allocation already provide equivalent recovery?" Evidence: `closed_loop_summary.md`, `gain_sensitivity_wn2/`, `fig_closed_loop_vs_loss.png`. Fault-aware allocation is an oracle (true a) unless stated.

| outcome | stiff PID (ω_n = 4) | soft PID (ω_n = 2) |
|---|---|---|
| Heading RMSE gap, NOM − FA, feasible cases | small: median 0.3–0.7°, max 2.7° | larger: median 0.8–1.9°, max 9.1° (G1 at 100 %, 25 % load: 31.3° → 22.2°) |
| Peak error just after onset | identical: it happens before the 2 s diagnosis delay ends | identical |
| Unintended translation, G2/G3 | FA ≈ 5× lower force, drift ≈ 10× lower | same |
| Unintended translation, G1 | FA *higher* | FA *higher* |

**Conclusion.** For *heading*, a well-tuned PID with nominal allocation is close to equivalent. Recovery benefit then appears only through translation, or through loop gain when feedback is soft. The research question therefore has stakes only when an unmeasured axis is constrained (G2, G3). It does not in G1.

**The cost of being wrong** (WRONG rows: healthy vehicle, reallocation with â = 0.5). Heading changes little. Translation suffers: G2 drifts 11–21 m and G3 10–19 m at 25–75 % load. That is comparable to the cost of *missing* a 30–50 % fault. This is exactly the trade-off the research question asks B5 to manage.

**Without a severity estimate, reallocation can be worse than doing nothing.** A 3-class B5 gives no severity, so `FA-fixed` assumes â = 0.5. For a true 10 % loss in G3 it *increases* unintended force (2.11 vs 0.54 N rms, 25 % load). By §5, the error scales with |a − â|. A2 needs either a severity estimate or a policy that does not depend on one.

---

## 10. Observability and identifiability

**Intuition.** You can only tell two causes apart if they leave different fingerprints in the signals you actually have.

**Regression view.** The yaw-moment deficit is

    ΔN(t) = Σ_i b_N,i (a_i − 1) f_i(t) + d(t)

The unknowns are (a_i − 1) and d, and their regressors are b_N,i f_i(t) and 1. A loss on thruster s can be separated from a constant load only if f_s(t) **varies**: its regressor must not be proportional to the constant. Loss on s can be separated from loss on j only if f_s(t) is **not proportional to** f_j(t).

**Passive (no extra excitation).** Pure-yaw demand through a symmetric allocator makes every command proportional to the same scalar τ_d. In all three geometries the regressors are perfectly correlated: |corr| > 0.99 in 100 % of windows. **Which thruster is weak is not identifiable from yaw alone without extra excitation.** Command variation (loss versus load) exists only in the ~10 % of 2 s windows that contain a maneuver (`observability_summary.md`).

**Gyro bias versus load, without vision (S1).** Under gyro bias b with heading from the integrated gyro, the loop holds ψ̂, so the true rate is about −b. The predictor sees the small command that drives this, so r_pred ≈ −b and R = r_gyro − r_pred ≈ (−b + b) + b = b, a constant. A constant load also gives a constant R. **R cannot separate them**: the GYRO_BIAS class needs the independent visual signal V = r_gyro − r_vis.

**Active probing with a null-space dither.** Add a small zero-mean thrust pattern v·A sin(2πf t) that produces no yaw on a healthy vehicle (§3). Under a loss on thruster j it produces

    N_dither(t) = (a_j − 1) · b_N,j · v_j · A sin(2πf t)

**Example:** G2, 30 % loss, A = 3 N: |N| = 0.3·0.2·3 = 0.18 N·m.

**Detection statistic.** The lock-in amplitude over a 2 s window (one full period at 0.5 Hz) is 2·mean((R − R̄)·sin 2πf t).
- **Medians:** healthy windows 0.0004–0.001 rad/s; 30 %-loss windows 0.03–0.14 rad/s, more than 30× apart.
- **Per window:** at a 0.02 rad/s threshold, 8 of 42 healthy windows false-alarm. All 8 are the windows 2–4 s after the reversal and return steps, where turn transients have energy at 0.5 Hz. Meanwhile 3–4 of 63–105 fault windows miss (`fig_dither_lockin.png`).
- **Consequence:** the dither test needs a causal gate, for example skipping windows where the reference rate or acceleration is above a threshold. Without one it would generate wrong reallocations during maneuvers.

**Which thruster:**

| geometry | lock-in sign separates |
|---|---|
| G1, G2 (v = (1, 1)) | port loss (−) from starboard loss (+): unique |
| G3 (v = (1, 1, −1, −1)) | {FP, RS} (+) from {FS, RP} (−): **pairs only** from yaw |

Separating G3 pairs needs another axis, such as accelerometer surge/sway. That is not studied here.

**Cost:**
- G1/G2: zero-mean surge oscillation of about ±4 cm (linearised); zero mean drift.
- G3: no wrench at all on a healthy vehicle.
- All: actuator effort and possibly acoustic noise.

**Caveat (honest limits):**
- Under sustained load, the open-loop healthy predictor settles at a false operating point (0.96 rad/s predicted while the vehicle holds heading). Its nonlinear damping then changes the residual's sensitivity about 4× between loaded and unloaded cases. A measurement-corrected predictor is needed (brief §5.3).
- The sign test assumes a known phase. A robust version uses in-phase and quadrature components.
- Lock-in amplitude scales with (1 − a), so it is a *candidate* severity estimate. This is not validated.

**Tests:** `test_predictor_is_causal` (changing future commands leaves past predictions untouched). The first version of this test used a common-mode change, which lies in the yaw null space and *correctly* changed nothing: §3 physics in action. Also `test_predictor_does_not_see_hidden_loss`.

---

## 11. Effect on the ML input features

- **Raw window:** 40 × (m + 4) at 20 Hz for 2 s. That is 40 × 6 for G1/G2 and 40 × 8 for G3, which changes the `DiagnosticResult` input contract and the C feature code.
- **Features 7 and 8 are redundant.** cov(u_suspect, R) and cov(u_other, R) have correlation −1.000 across windows in every geometry without dither (`observability_summary.md`). Logistic regression copes with regularisation, but the model effectively has 7 features, and the coefficients of 7 and 8 are not separately interpretable. Say this before an examiner does.
- **The lock-in amplitude is a strong candidate feature** if dither is adopted. It is causal (issued dither phase, past residuals) and would have to be applied identically for all four policies (C-F, C-A, L-F, L-A). *Proposal only*: it changes the feature specification.
- **Rate consistency.** The control rate must be an integer multiple of the 20 Hz diagnostic rate. A first run at 50 Hz silently produced 25 Hz windows, because round(2.5) = 2 in Python. An assertion now guards this. Port the same check to C.

---

## 12. Heading estimation S1/S2/S3

**S1 (gyro only).** ψ̂ = ψ₀ + ∫ r_gyro dt, so the error is ∫ b dt = b·Δt. For b = 0.01 rad/s over 45 s that is 0.45 rad = **25.8°** (simulated: 25.8 ± 0.1°). The controller faithfully follows the wrong heading.

**S2 (gyro + camera-only rate).** Bias update on each valid visual sample: b̂ ← b̂ + K (ḡ − r_vis − b̂) with K = 0.05. Here ḡ is the gyro averaged over the *same* exposure interval, taken from a buffer.
- **Steady noise:** σ_b ≈ σ_vis·√(K/(2 − K)) = 0.02·0.16 = 0.0032 rad/s. The 10 s late mean has SD 0.002 over 8 seeds.
- **Bias is estimated, but heading is not bounded.** Residual bias still integrates into heading error (S2 with bias: 1.8 ± 1.0° RMSE, final 2.2 ± 1.9°). With **no** bias, S2 is worse than S1 (1.8° vs 0.1°), because the estimator feeds camera noise into the heading. Bias updates should therefore be **gated**: frozen until the disagreement is persistent.
- **Time alignment:** if the comparison uses the gyro at arrival instead of capture time, the innovation contains ≈ δ·ṙ during turns. That is a false "gyro bias" during every turn: max |b̂| reaches 0.085 rad/s at 0.3 s delay, versus 0.009 aligned, with no bias present (8-seed means). This is the brief's warning about false gyro-bias detections during visual delay, now quantified.

**S3 (gyro + target-referenced heading).** A 2-state Kalman filter x = [ψ, b]. The gyro is the input. The delayed ψ_vis is compared with the estimate stored at capture time, and the correction is applied now.
- **Bias:** with the target visible, the bias converges (0.0100 ± 0.0001 rad/s) and the final heading error is 0.05°.
- **Visibility limit:** a stationary target is visible only for |ψ| < 30° (80° FOV with a 10° margin). The ±60° maneuvers leave it, so corrections occur only near 0°. With an outage covering the brief zero-crossing, RMSE rises from 2.8° to 9.2°.

**Independence rule.** The fused S3 heading contains the gyro. A B5 gyro cross-check must use r_vis or ψ_vis directly, never the fused estimate (`sensing.py` docstring). Outage samples are never turned into zero rates (`test_outage_never_produces_visual_update`).

---

## 13. Computation on the STM32 (estimates, not measurements)

The target board (STM32F412 class, Cortex-M4F) still needs its RAM, flash and clock confirmed on the ST datasheet (C-04).

| function | G1/G2 | G3 |
|---|---|---|
| Nominal allocation | closed form, ~10 multiply–adds + saturation | pseudo-inverse 4 × 3 (12 MAC) + saturation scaling |
| Bounded allocation with priority | 2 variables: analytic case split | exhaustive active-set: ≤ 3⁴ = 81 cases × (3 × 3 solve + checks) ≈ 10⁴ flops, **deterministic upper bound** |
| Fault-aware with fixed â | same as above with scaled columns | same; or a 1-D LUT for yaw-only demand: 1601 × 4 float32 = 25.6 kB per â |
| Feature window | 40 × 6 floats = 960 B | 40 × 8 floats = 1.3 kB |
| Lock-in | 40 MAC | 40 MAC |
| Logistic regression (3 classes × 8 features) | 24 MAC + softmax | same |

None of this has been compiled or timed. "Fits easily" is a reasoned estimate until PIL timing (SR-EMB-03) measures it.
