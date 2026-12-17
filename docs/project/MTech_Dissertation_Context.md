# M.Tech dissertation project context

**Working title** — Fault Diagnosis and Graceful Degradation for ROV Heading Control  
**Researcher** — Anandhu Prakash · BITS Pilani WILP · M.Tech in Artificial Intelligence and Machine Learning  
**Planning snapshot** — 17 December 2026 · India Standard Time · B5 + A2 primary · A1 reserve

## 1. Read this first

I am studying a decision that an underwater robot has to make when it turns more slowly than expected. Has a thruster weakened? Is the vehicle pushing against a current or tether? Is the gyro reporting the wrong turn rate? The same observation can suggest all three. If the vehicle assumes a thruster is weak every time this happens, it may redistribute thrust when the propulsion system is healthy. If it waits indefinitely, it may miss a fault it could have recovered from.

My dissertation combines two ideas into one closed-loop experiment on a single remotely operated vehicle (ROV).

- **B5 asks what has probably happened.** It compares issued thruster commands, the response expected from a healthy vehicle, the gyro reading and, when available, an independent visual estimate of rotation. It may report insufficient evidence.
- **A2 asks what the vehicle is allowed and able to do.** A deterministic embedded supervisor checks the evidence, measurements, operator permissions and remaining yaw authority. It decides whether to keep the nominal allocation, use a bounded recovery policy, enter a reduced mode or inhibit actuation.
- **The experiment asks whether the resulting actions are better.** Classification accuracy alone cannot tell us whether heading was recovered or whether a healthy vehicle was unnecessarily reconfigured.

**Primary research question**

> At a comparable rate of successful heading recovery from physically recoverable thruster faults, can a learned diagnostic that is allowed to abstain reduce incorrect thrust reallocations compared with a classical residual-based diagnostic that has the same option?

The strongest comparison gives both methods the same information, a fair opportunity to defer and the same downstream supervisor. Two additional forced-decision variants help isolate the value of abstention. A simpler classical method winning is a valid dissertation outcome. A carefully demonstrated limit on what the sensors can distinguish is valuable as well.

**Use this as a working research brief.** The topic, engineering preferences and schedule come from my planning. Equations, example fields, test cases and implementation suggestions below are a starting design. None of the planned experiments are presented as completed. When an actual repository, run log or supervisor decision becomes available, reconcile it with this snapshot before making progress claims.

### Where to look for a specific task

| Task | Read |
|---|---|
| Explain the idea to a guide or prepare a proposal | Sections 1–4 and 15 |
| Build the plant, controller or Simulink model | Sections 5–7 |
| Develop camera processing, data or AI | Sections 6, 8 and 9 |
| Write firmware or integrate ROS 2 | Sections 7, 10 and 12 |
| Design an experiment or interpret results | Sections 4, 9, 11 and 12 |
| Decide what to work on next | Sections 13, 14 and 16 |

## 2. My background and constraints

I work in automotive embedded software and want to move toward hardware-integrated robotics, particularly marine and offshore exploration. Longer term, I am interested in extreme-environment robotics, autonomy for space systems and a possible PhD. The academic focus is AI/ML, with a planned Computer Vision specialization and AI/ML for Robotics as an elective. Help me develop a research argument I can defend as well as an engineering implementation I understand.

I am comfortable thinking in terms of software components, state machines, interfaces, abstraction, diagnostics, arbitration and verification. I am still building depth in hydrodynamics, system identification, control allocation, camera geometry, signal processing and uncertainty-aware machine learning. Introduce a new concept with a physical example, then give the equation, units, assumptions, implementation and a way to catch mistakes. When explaining an algorithm, show what data enters it and what decision changes because of its output.

| Resource | Planning assumption |
|---|---|
| Time | Working alongside a full-time job. Budget roughly 10 focused hours per week during preparation. Re-estimate from actual availability. |
| PC | ASUS TUF A17, Ryzen 7 4800H, 24 GB DDR4, RTX 3050 laptop GPU with 4 GB VRAM. Start with CPU-friendly experiments. |
| Development | Linux. Keep ROS 2 inside Podman/Distrobox. Check the active distribution and installed tools before giving system commands. |
| Embedded target | STM32 Nucleo-144 with portable C and FreeRTOS. Nereid documents a NUCLEO-F412ZG. Confirm the actual board, target configuration and flash path before assuming a match. |
| Sensing | Camera and IMU are the intended sensor set. Confirm models, calibration, clock sources, rates and synchronization. A gyro is part of the IMU. |
| Validation | Hybrid simulation and bench evidence. No guaranteed access to a pool, working underwater vehicle, thrust stand, calibrated reference sensor, DVL, sonar, motor current or RPM feedback. |
| Tools | Simulink is my recent preference for modelling the Fossen plant. Python is useful for scenario generation, reference checks, analysis and ML. Portable C owns the deployable control logic. |

Do not put a second vehicle, expensive equipment, complete underwater hardware, a photorealistic simulator or a GPU-heavy training workload on the critical path.

## 3. Project identity, ownership and evidence

This is a **separate dissertation project**. My Nereid ROV is a potential vehicle platform and a source of reusable engineering work. Keep the dissertation in one dedicated repository with its own requirements, experiments and evidence. The final project name and repository location remain open. Use the descriptive title until I confirm a name.

The older Nereid preparation plan suggested keeping everything inside Nereid. My later decision was to separate the dissertation and take over useful pieces. Reuse only what saves time and can be understood, tested and traced. Write the project-specific experimental design, fault scenarios, diagnostic comparison and integration deliberately. An old starter archive is optional reference material.

The [Nereid README](https://github.com/goldr0g3r/nereid-rov) describes an existing host firmware baseline with mode management, fault management, watchdog supervision and a FreeRTOS POSIX path. Its status note is dated October 2026. Inspect the actual revision and rerun relevant tests before treating any component as verified in this project. A passing host test in Nereid establishes no dissertation result by itself.

[Project Legion](https://github.com/goldr0g3r/project-legion) describes a different direction involving mother–daughter vehicles, station keeping and residual reinforcement learning. Keep that scope separate. For this dissertation, learning estimates the likely cause of an observed response. The control law and authority to act remain explicit and testable.

### What is settled and what is still open

| Status | Decision or evidence |
|---|---|
| Selected | One ROV, heading hold and heading changes, B5 diagnosis feeding A2 supervision, a classical comparator, a learned diagnostic and a measured closed-loop comparison. |
| Planned | Model-in-the-loop (MIL), portable C, software-in-the-loop (SIL), STM32 processor-in-the-loop (PIL), sensor bench work and optional hardware-in-the-loop (HIL). |
| Working choices | One named thruster loss, two relevant command channels, gyro bias, external torque, a 20 Hz diagnostic, two-second history and logistic regression. Revisit only with a reason. |
| Unresolved | Actual geometry, actuator limits, heading reference source, parameter values, sample periods, exact response to degraded measurements, model placement, evaluation thresholds and official academic deadlines. |
| Evidence still needed | A running plant, passing firmware build for this project, matched traces, board feedback, physical sensor recordings, a frozen dataset, model results and documented academic acceptance. Check for newer evidence before assuming any item is missing. |

## 4. Why the diagnosis is difficult

Suppose the suspect thruster should contribute a signed yaw moment q. Its actual effectiveness is a, where 1 means nominal, and an independent external moment d acts on the vehicle. In a simplified instantaneous example the difference between actual and expected moment is

    discrepancy = (a − 1) q + d

| Commanded contribution q | 40% loss, a = 0.6 and d = 0 | Healthy thruster, d = −0.4 N·m |
|---|---:|---:|
| +1 N·m | −0.4 N·m | −0.4 N·m |
| −1 N·m | +0.4 N·m | −0.4 N·m |

During the first interval the two explanations are identical in this simplified model. After reversing the command, a constant external load and a proportional effectiveness loss produce different discrepancies. This motivates varying the command during a controlled experiment. The vehicle actually observes angular motion after inertia, damping, actuator lag and sensor delay. It has no assumed direct measurement of the moment discrepancy.

A changing external load can still imitate loss. At negligible thrust even a serious loss may be invisible. With equal and opposite commands on two thrusters, their histories may be perfectly correlated up to sign. In that case a single yaw measurement may not identify which thruster weakened. Restrict the primary experiment to one named suspect, declare it before data generation and use opposite-side loss as a challenge case. Do not claim arbitrary thruster localization.

The camera can help determine whether the gyro agrees with independently observed motion. If both sensors agree the vehicle turned slowly, that supports a real motion discrepancy. It does little by itself to distinguish a tether load from a weak thruster. If the gyro disagrees with reliable visual rotation, investigate sensor error, time alignment and frame conventions. Poor vision can be wrong too.

### First feasibility experiment

Run the same reference schedule, initial conditions, nominal controller and matched external conditions across four episodes. Keep fault-specific recovery disabled for these first diagnostic traces.

| Episode | Hidden intervention | What to inspect |
|---|---|---|
| H0 | Healthy, low load | Nominal tracking and the residual floor caused by noise and model mismatch. |
| H1 | Healthy with external torque | A load that initially mimics the apparent deficit in F1. |
| F1 | Progressive loss on the selected thruster | How response varies with the suspect command and whether usable authority remains. |
| F2 | Gyro bias step or ramp with healthy actuation | Difference between measured and independently estimated rotation, including feedback-induced real motion. |

Include steady hold, a commanded turn, a reversal and a settling interval. Match the reference, not the resulting commands when feedback differs. For a separate open-loop identification check, replay exactly the same issued commands. Keep that result distinct from closed-loop performance.

Plot reference and true heading for evaluation, the two issued commands, expected rate, gyro rate, valid visual rate, residuals and diagnosis. Mark an interval of genuine ambiguity and one where the evidence changes. Then compare nominal allocation against a bounded recovery policy with known fault identity in a clearly labelled **oracle feasibility run**. Reserve this privileged information for the feasibility check.

Proceed if there is a meaningful recoverable case and at least one realistic situation where the available evidence distinguishes causes requiring different actions. If either fails, check geometry, controller tuning, signs, time alignment and excitation before trying a larger neural network.

## 5. Mechanics, plant and healthy predictor

### 5.1 The narrow plant and the larger model

Use the [Fossen marine craft formulation](https://www.fossen.biz/html/marineCraftModel.html) as the modelling reference. The six-degree-of-freedom Simulink diagram describes the broader vehicle. The dissertation initially tests a reduced yaw model. State which couplings the reduction omits. A one-axis result supports a heading claim only. Translation is unconstrained, and a yaw-only model cannot measure position drift.

Use a forward–starboard–down body frame and a north–east–down navigation frame. In the level, yaw-only approximation, positive yaw turns the nose toward starboard. Let ψ be heading in radians and r be body yaw rate in rad/s. For general three-dimensional motion, body r and the Euler heading derivative can differ.

A proposed reduced model with positive drag coefficients is

    ψ_dot = r
    J_eff r_dot = Σ b_i a_i f_i + τ_ext − D₁ r − D₂ |r| r
    T_i f_dot_i = F_i(u_i) − f_i

- J_eff is the effective yaw inertia in kg·m², including the chosen added-inertia convention. It must be positive.
- u_i is the final bounded command issued to actuator i. Specify its units and sign. F_i maps the command to nominal steady thrust in N. f_i is the lagged nominal force and T_i is the time constant in seconds.
- b_i is the signed yaw moment arm in metres. For location (x_i, y_i) and horizontal direction (d_x, d_y), use x_i d_y − y_i d_x. Verify with a sketch and a single-thruster test.
- a_i is the hidden effectiveness multiplier. Apply the fault once. Document whether it affects steady thrust, lagged force or a different mechanism. The example applies it to lagged force.
- τ_ext is an external moment in N·m. Linear and quadratic damping terms must oppose rotation. A prescribed moment represents an equivalent load. It does not establish a spatial ocean-current or tether model.

For two parallel forward-facing thrusters at lateral offsets −ℓ and +ℓ, the yaw moment is ℓ times port force minus ℓ times starboard force. This is a sign example, pending actual geometry. If net surge is constrained to zero as well, available yaw changes. Never carry the yaw-only authority claim into that case without recomputing it.

### 5.2 Simulink implementation order

1. Create a versioned parameter set containing values, units, provenance, plausible ranges and whether each is measured, estimated or assumed. Keep simulated truth parameters separate from nominal controller and predictor parameters.
2. Build command mapping, limits and lag. Check sign, saturation, reversal and steady response on each channel.
3. Apply hidden effectiveness, project forces into yaw moment, add the external moment, subtract damping, divide by inertia and integrate rate and heading. Wrap the heading error at the controller boundary.
4. Add sensor sampling, bias, noise, delay and dropout. Split the measurement bus from the evaluation-only truth bus. Define the solver, integration step, sampling periods and rate transitions explicitly.
5. Instantiate a separate healthy predictor. Feed it issued commands and permitted historical measurements. Change the plant parameters during one test and verify that the predictor parameters stay unchanged.
6. Close the nominal feedback loop, then enable faults, logging and policy comparisons. Compare against simple analytical cases and repeat with a smaller integration step to check numerical sensitivity.

For a later 6-DOF version in still water, organize the model around M ν_dot = τ_thr + τ_ext − C(ν)ν − D(ν)ν − g(η) and η_dot = J(η)ν. Solve the mass system, integrate body velocity and then integrate the kinematics. Verify frames, hydrostatics, added mass and damping before claiming higher fidelity. A relative-current formulation needs explicit relative velocities and consistent force definitions. Avoid counting the same load twice.

Use one authoritative plant for reported experiments. If Simulink access, licensing or automation prevents progress, implement the small yaw plant in Python from the same equations and tests. Record which version produced each result. Avoid maintaining two full simulators.

### 5.3 Timing and the healthy reference

At a scoring instant k, predict r_hat[k] using the commands already issued through the preceding interval, together with any permitted prior state estimate. The healthy predictor has no access to the fault switch, effectiveness, true load, true yaw or future measurements. If correcting drift using a measurement, compute the innovation before incorporating that measurement. Document initialization, warm-up and reset.

A useful causality test is to alter all future measurements and verify that the current features and decision are unchanged. Another is to change a hidden label while keeping the observable stream fixed. No online output should change. A perfectly synchronized copy of true simulated state would make the experiment artificially easy.

## 6. Sensors, heading estimation and the Computer Vision contribution

There are two separate questions. What rate is the vehicle turning at? What heading should the controller believe it has reached? A gyro measures angular rate. Integrating biased rate accumulates heading error. A camera-derived rate can corroborate rotation without giving a drift-free absolute heading.

For every reported experiment specify the initial heading, reference frame, estimator, measurement validity and how heading is maintained during outages. A short simulated run can start from a known initial orientation and propagate sensor readings. If a simulated compass or external orientation reference is added, label it as an additional sensing assumption. Never feed the controller true simulated heading in a claimed sensor-limited trial. An ideal-heading controller can serve as a separately labelled upper bound.

### Planned visual measurement

Start with a controlled camera–IMU bench setup viewing a fixed textured scene or a calibrated planar target. A useful first implementation estimates camera orientation relative to a fixed target from known geometry. Compute relative rotation between accepted observations, transform it into the body frame and divide the appropriate signed rotation by the actual time interval. Verify turning direction against a simple known motion. A more general feature-tracking method can follow if time permits.

- Calibrate intrinsics, distortion and camera-to-IMU orientation. Record whether the rotation represents camera motion or apparent scene motion. Test both turning directions.
- Record capture time and arrival time. The rate belongs to an interval between exposures. Compare with the gyro integrated or averaged over the corresponding interval. A late observation becomes available only after it arrives.
- Define acceptance checks for target visibility or feature support, reprojection error, blur, elapsed time and implausible jumps. Record a validity mask and age. An invalid estimate must never silently become a measured zero rate.
- Include static holds, steady turns, reversals, partial occlusion and light changes. Check for false gyro-bias detections during visual delay. Document any shared IMU information in the visual algorithm because it weakens independence.
- If using visual-inertial odometry that already fuses the same gyro, describe the correlation. Prefer a camera-only rotation estimate for the specific independent cross-check.
- A synthetic delayed noisy visual rate tests the logic under assumed sensor performance. Only an actual image-processing pipeline and its evaluation support a computer vision implementation claim.

**Ablation for the specialization.** Compare the same diagnostic approach with and without visual evidence. Retrain and recalibrate on the same training and development groups for each sensor configuration. Report gyro-bias confusion, wrong reallocations, recovery and coverage under clear vision, intermittent vision and prolonged outage. If a formal Computer Vision requirement applies, verify the academic criteria early and make the image-based rotation estimation and its failure analysis a substantive work package.

## 7. Controller, allocation and A2 supervision

### 7.1 Nominal control and post-fault capability

For the first test, use a simple PD heading controller. With a constant reference during each hold interval, e = atan2(sin(ψ_ref − ψ_est), cos(ψ_ref − ψ_est)) and τ_req = Kp e − Kd r_est. Add integral action only if steady-load error warrants it, with anti-windup, reset rules and bumpless mode transitions. Freeze the nominal gains across diagnostic comparisons.

The allocator maps requested yaw moment to bounded thruster commands. For a simple yaw-only static authority calculation let c_i = b_i a_i and allow force between L_i and U_i. With independently bounded channels,

    τ_min = Σ min(c_i L_i, c_i U_i)
    τ_max = Σ max(c_i L_i, c_i U_i)

This is a steady-state envelope. Slew limits, lag, simultaneous force requirements and shared power limits can reduce reachable authority over a particular time. Evaluate the required direction and both limits. A controller may be able to hold heading under a constant load while lacking enough moment for a rapid recovery.

**Illustration only.** With ±0.2 m signed arms, each channel capable of ±10 N, and one channel at 60% effectiveness, the nominal envelope is ±4 N·m and the degraded envelope is ±3.2 N·m. A 2 N·m demand fits the static bound. A 3.5 N·m demand exceeds it. Neither statement alone proves the transient heading criterion.

Keep two distinct calculations.

1. **Offline recoverability** uses declared scenario truth and a preselected feasibility test independent of the candidate method. Check the static envelope, then use a fixed reference recovery policy with known fault conditions to evaluate timing and dwell. Call that subset “recoverable under the reference policy” when a full physical feasibility proof is unavailable.
2. **Online permission** uses only a conservative bound, a justified estimate or a prevalidated policy for the diagnosed fault class. The three-class model provides no severity estimate. A score of 0.9 for loss does not mean a 90% loss. Do not secretly substitute the simulated effectiveness. If the policy requires a lower effectiveness bound, document how it is obtained and what happens outside it.

One starting policy is to reduce reliance on the suspect channel and solve for the remaining bounded command using a declared conservative effectiveness assumption. Compare against leaving the nominal allocator alone. Log the requested moment, assumed available range, saturation, final command and achieved simulated moment for evaluation. If the ordinary controller already solves every case equally well, report that result and revisit the operating range before arguing that reallocation adds value.

### 7.2 Decision sequence

The following is a proposed testable priority order. Define the exact output of each fallback for the simulated mission before testing. Inhibit denotes the configured disabled command for the bench. Any physical vehicle needs its own hazard assessment and independent inhibit path.

| Priority | Situation | Expected behavior |
|---|---|---|
| 1 | Operator inhibit, disarmed state or overriding fault | Withhold propulsion permission, override any learned output, log the reason and obey the defined rearm procedure. |
| 2 | Critical feedback missing, stale, invalid or inconsistent | Exit unsupported automatic control within its declared timeout. Use the predefined fallback. |
| 3 | Gyro suspected unreliable | Do not enter a thruster-loss policy. Use independent validated heading feedback only if its validity and reference are sufficient. Otherwise degrade or request operator intervention. |
| 4 | Fresh, persistent named loss and sufficient conservative authority | Permit bounded reallocation. Check limits and continue monitoring feasibility. |
| 5 | Named loss with inadequate or unknown authority | Limit demand or enter the declared reduced mode. Log inability to meet the requested maneuver. |
| 6 | Diagnosis stale, ambiguous, missing or insufficiently informative | Withhold new fault-specific permission. Expire prior permission according to a documented transition rule. Continue bounded nominal control only while its feedback remains trustworthy. |
| 7 | Healthy evidence and all prerequisites valid | Use nominal bounded allocation, subject to release hysteresis after a previous fault. |

An unavailable diagnostic and an unavailable critical sensor are different events. A valid neutral command and a missing command are also different. Define separate flags for these. Use persistence, entry and exit thresholds, timeouts and recovery dwell to avoid mode chatter. Fresh operator inhibit must bypass persistence delays.

For an already active recovery that loses evidence, define the allowed transition, including any bounded ramp, before evaluating the policy. Revoking authorization must not leave an old command latched indefinitely. Check the controller integrator, stored commands and predictor on reset. Log the reason for each transition.

### 7.3 One control tick

1. Acquire the latest eligible sensor samples and operator state. Validate age, order, flags and finite values.
2. Form the current healthy prediction from past issued commands. Align the available sensor evidence and update features when a diagnostic tick is due.
3. Obtain B5 evidence or reuse a still-valid earlier result. Retain the underlying sample time so repeated packets cannot make old evidence fresh.
4. Compute the nominal request from an eligible heading estimate and the candidate allocation. A2 arbitrates permissions and selects the allowed policy. Apply final bounds and the overriding inhibit check.
5. Record the command actually issued before hidden degradation. The plant uses this command to advance to the next state. Keep true fault effects in a separate evaluation path.

The nominal controller, diagnostic, sensor streams and plant may run at different rates. Define their sample-and-hold behavior. A control tick must not block waiting for Python, ROS 2, a camera frame or a new classifier result.

## 8. B5 diagnosis and the first learned model

### 8.1 Three labels and one decision to defer

| Training label | Meaning | Common mistake to avoid |
|---|---|---|
| HEALTHY | No target hardware fault, including operation under a current or tether load. | Labelling every tracking error a thruster fault. |
| THRUSTER_LOSS | Reduced effectiveness of one identified actuator. | Giving the algorithm the hidden loss percentage or treating any actuator anomaly as this named loss. |
| GYRO_BIAS | An injected gyro offset or drift under the declared sensor model. | Claiming every gyro–vision disagreement proves gyro failure. |

INSUFFICIENT_EVIDENCE is an output decision. It is separate from the physical class label. Invalid input, low score, poor excitation and conflicting evidence should have distinguishable reason codes. Keep simultaneous faults, severe visual corruption and other actuator failures outside the initial three-class training definition. Evaluate them as challenges with explicitly limited expectations.

### 8.2 Causal input contract

At the proposed 20 Hz diagnostic rate, take the most recent 40 eligible samples covering two seconds of history. The control frequency is independent. For two channels the raw window is 40 × 6.

| Field | Meaning |
|---|---|
| u_port, u_starboard | Final issued commands after policy selection, saturation and rate limits, before any simulated loss. Align to the response interval. |
| r_gyro | Measured yaw rate in rad/s. |
| r_pred | Causal healthy-model prediction for that interval in rad/s. |
| r_visual | Camera-derived yaw rate in rad/s after alignment, or the documented missing placeholder. |
| visual_valid | Validity of the corresponding visual observation. Store age and source timestamps alongside the window. |

With m command channels the raw shape is 40 × (m + 4). Update the feature definition and test vectors if geometry changes. Repeated held camera estimates are not independent frames. Document how the mask and age behave when camera sampling is slower than diagnosis.

Define R = r_gyro − r_pred and V = r_gyro − r_visual. Use only valid, time-aligned pairs for V. The first eight features are

1. Mean R.
2. Root-mean-square R.
3. Mean V over valid observations.
4. Root-mean-square V over valid observations.
5. Fraction of valid visual samples.
6. Standard deviation of the suspect thruster command.
7. Covariance of the suspect command with R.
8. Covariance of the other command with R.

Define the covariance divisor, minimum valid observations, lag convention, mask treatment, zero-variance handling and warm-up behavior once in a versioned specification. When all vision is missing, give both visual summaries a consistent finite placeholder and set valid fraction to zero. Ensure the missingness pattern cannot identify the injected class. Test a window by hand and in Python before implementing it in C.

### 8.3 Classical comparator

Start with residual thresholds derived from nominal variability, gyro–camera disagreement, command excitation and the direction of command-correlated mismatch. Use the same observable histories as the learned method. Describe the expected signs from the geometry before encoding a rule. Include persistence and an explicit ambiguity region for the selective version.

For example, sustained reliable gyro–vision disagreement may support a gyro hypothesis. A response deficit that follows the expected effect of reversing the suspect command, with gyro and vision agreeing, may support a loss hypothesis. A nearly constant unexplained load without enough command variation may be ambiguous. Test these rules against lag, controller-induced correlation, noise and changing loads. Neither a covariance sign nor a residual threshold establishes causality on its own.

### 8.4 Learned comparator

Start with standardized multinomial logistic regression. Fit all transforms on training groups only. For a feature vector x, compute z_j = w_jᵀ x + b_j for each class and convert scores with stable softmax. Train using multiclass cross-entropy with documented regularization and weighting. Save class order, preprocessing, coefficients, intercepts, calibration parameters and decision thresholds together.

On held-out development groups, examine calibration and confidence distributions by class and condition. Calibrate if justified. Use separate calibration and threshold selection groups when enough data exist, or grouped out-of-fold estimates within development data. Retain an untouched final test set.

For selective diagnosis, require suitable evidence and a calibrated score above a validation-selected threshold for that class. Use the same mandatory validity and safety checks in all variants. For forced diagnosis, return the top class under otherwise valid conditions without the optional diagnostic rejection rule. A forced class is never an instruction to override A2. Count rejection reasons so the effect of learned uncertainty is distinguishable from missing inputs.

Only consider a small causal temporal model if there is a specific failure pattern in the simple features, enough independent runs and a deployment budget. Compare any additional model against the same frozen baselines. Avoid expanding the project into reinforcement learning, end-to-end control or underwater object detection.

## 9. Data generation and evidence hygiene

The main dataset should be generated from controlled episodes because the experiment requires synchronized issued commands, fault onset, known injected cause and repeatable closed-loop interventions. A camera–IMU dataset can test parts of a vision pipeline. Without synchronized actuator commands and suitable fault labels it cannot independently establish thruster diagnosis performance.

**Pilot plan** — 12 independently seeded maneuver groups × 4 matched episodes = 48 episodes. A starter split is 8 groups for training, 2 for development and 2 locked for a pipeline check. This is a debugging dataset. Determine final scale from independent groups, uncertainty, coverage of conditions and learning curves. Preserve fresh groups for the final dissertation evaluation.

- Vary hold lengths, step amplitudes, both turn directions, reversals, ramps and weak excitation. Balance the relationship between maneuver type and class.
- Randomize fault onset, rate of progression, severity and run order. A 30–50% loss is an illustrative stress range. Define both milder and more difficult cases if the geometry supports them.
- Put loads on faulted runs as well as healthy runs. Include steady, varying and deliberately confounding moments. Vary actuator response, inertia, damping, noise, time offsets, visual latency and missingness.
- Keep all matched variants of one underlying trajectory, all overlapping windows from a run and related sensor recordings in the same split. Split groups before feature fitting, augmentation or window sampling.
- Label each window by status at its decision time. Explicitly mark onset-straddling windows for analysis. Pre-onset windows from a fault episode still represent healthy hardware until the fault starts. Declare how ramp onset and the first actionable severity are defined.
- Do not use run identifiers, scenario names, fault flags, hidden severity, onset time, true pose, achieved post-fault force or future samples as features. Check for indirect leaks through file order, padding, class-specific sample counts or simulator reset artifacts.
- For development, begin with nominal-policy data. When a policy is closed around the plant, the policy changes future commands. Test whether a classifier is recognizing its own previous intervention. Separately report initial detection and behavior after switching. Keep all policy variants of one scenario in one group.

### Proposed data separation

| Stream | Contents | Permitted use |
|---|---|---|
| Observable telemetry | Timestamp, sequence, issued commands, IMU, aligned vision, masks, age and nominal prediction. | Runtime inputs and feature generation. |
| Decisions | Method, evidence, score, rejection reason, selected mode, permission, bounds and final commands. | Replay and action analysis. Exclude policy identifiers from model inputs. |
| Hidden truth | Seed, fault identity, effectiveness, bias, true motion, applied load and intervention timing. | Offline labelling, oracle feasibility checks and evaluation only. |
| Run manifest | Commit, build, parameter hash, scenario group, split, initial state, clock settings, model version and data origin. | Reproducibility and audit. |

Mark each stream or channel as simulated, physically measured, estimated or software-injected. A physical gyro trace with a software-added bias is useful hybrid evidence. It cannot establish the occurrence of a natural hardware fault.

## 10. Software architecture and deployment

Preserve the automotive principle of one owner for propulsion permission. Keep hardware drivers, timing adapters and the communication transport outside the portable decision logic. Reuse Nereid's layered structure where useful without requiring a complete AUTOSAR stack.

| Component | Initial placement | Responsibility |
|---|---|---|
| Scenario runner and plant | PC, Simulink or approved Python implementation | Advance state, inject hidden faults, produce measurements and isolate truth. |
| Vision and healthy reference | PC initially | Estimate visual rotation, align timestamps and generate nominal rate predictions. |
| B5 | PC initially | Produce a classical or learned diagnostic with the same interface. Train only on the PC. |
| Heading controller, allocator and A2 | Reference model, then portable C on host and STM32 | Own state, permissions, limits and final command selection. |
| FreeRTOS and target adapter | STM32 | Schedule work, handle hardware I/O, enforce timeouts and record timing. |
| ROS 2 | PC container | Scenario orchestration, logging, visualization and replay. Keep a small headless test path. |
| Evaluator | PC offline | Join truth and outcomes, compute metrics, regenerate plots and tables. |

The December architecture places B5 on the PC. The earlier schedule aimed to run the small classifier on STM32 later. Treat these as staged configurations. A useful first PIL loop has PC diagnosis and a real board making the control decision. A stronger follow-up moves feature extraction and the linear classifier onto the MCU after agreement tests. State explicitly whether healthy prediction, vision, feature extraction, inference and supervision ran on the PC or the board in every result.

### Proposed interfaces

- **MeasurementFrame** carries sequence, simulation or acquisition time, heading estimate and validity, gyro rate and validity, visual rate and validity, measurement age, reference and operator flags. Send only the subset required by the receiving component.
- **DiagnosticResult** carries evidence end time, generation time, sequence, method version, selected class, confidence or comparable rule score, validity, abstention, reason and optional suspect channel. Define score semantics separately for rules and probabilities.
- **ControlResult** carries sequence, selected mode, reason, permission, requested moment, active bounds, issued commands, saturation flags and execution timestamps.
- **EvaluationTruth** stays outside the command and sensor protocol. No runtime component should be able to read a scenario's label by convenience.

For a serial bench link, define framing, message version, payload length, byte order, units, numeric representation, integrity check, sequence, timestamp, timeout and resynchronization. Handle duplicates, late packets, counter wrap, startup and reset. Use a logical simulation clock for lockstep dynamics and independent monotonic clocks for timing measurements. Do not subtract timestamps from unsynchronized clocks.

For embedded C prefer explicit initialization, fixed-size storage, bounded runtime, a clear state structure and a step function with testable inputs and outputs. Test NaN and infinity, out-of-range commands, timer wrap and stale data. Isolate HAL, serial and FreeRTOS calls in adapters. If adopting Nereid's VehicleMode component, integrate the A2 decision through its existing permission path so two modules cannot independently enable propulsion.

## 11. Experiment design and success criteria

### 11.1 The four policies

| ID | Diagnosis | Optional rejection | What the comparison reveals |
|---|---|---|---|
| C-F | Classical residual rules | Forced | Reference behavior when a diagnosis is required. |
| C-A | Classical residual rules | Allowed | How much the classical method gains from deferring. |
| L-F | Logistic regression | Forced | Effect of learning with forced decisions. |
| L-A | Logistic regression | Allowed | Main candidate for the closed-loop comparison with C-A. |

Use the same observation budget, scenario groups, control gains, actuator limits, mandatory validity checks and A2 logic. Tune the classical baseline seriously. Keep nominal-only and oracle-recovery runs as additional engineering references. Run all policies from matched initial conditions with identical exogenous histories. Precompute time-indexed disturbances or use independent random streams so a skipped function call cannot change the weather or noise in one variant.

Replay measures how methods handle identical observations. Closed-loop runs measure the consequences of different decisions. Never infer recovery performance solely from a fixed telemetry replay.

### 11.2 Freeze the scoring rules before final evaluation

| Quantity | Proposed operational definition |
|---|---|
| Wrong reallocation | A healthy or gyro-bias episode with at least one actual entry into the named-thruster recovery policy when that loss is absent. Divide by eligible episodes and report healthy-load and gyro-bias strata separately. Count repeated entries additionally. |
| Successful recovery | An eligible fault episode reaches a predeclared true wrapped heading-error band within a time limit and remains there for a minimum dwell while respecting the chosen limits. Count success regardless of whether reallocation was necessary. |
| Recovery rate | Successful recoveries divided by the same independently selected recoverable episodes for every method. Keep infeasible cases in a separate outcome table. |
| Detection and action delay | Time from declared fault onset to first correct persistent label, then time to permitted action. Report misses and timeouts alongside delays. |
| Heading quality | Wrapped true heading-error RMSE, peak absolute error and integrated absolute error during a specified interval. Also show estimated error during biased-gyro cases. |
| Coverage and selective risk | Accepted diagnoses divided by eligible decisions, and wrong labels divided by accepted decisions. Show invalid-input counts separately. If no decisions are accepted, risk is undefined. |
| Operational burden | False degraded entries per healthy hour, time in fallback, unnecessary switches, saturation fraction and recovery attempts outside the feasible envelope. |
| Embedded performance | Execution-time distribution, p99, largest observed duration, deadline misses over scheduled cycles, memory and transport latency. Identify the exact measured code and clock. |

Predefine the heading band, recovery horizon, dwell, scoring start, minimum observation duration, feasibility policy, required recovery level, matching tolerance and treatment of missing data. Hold the reference steady for the scored recovery interval or define error against a specified moving trajectory. Decide in advance how to report episodes that never leave the band. Separate maintained tracking from return after a genuine excursion.

**Matched recovery procedure**

1. On development groups, sweep each method's permitted diagnostic thresholds. Plot wrong-action rate against successful recovery rate. Include always-nominal behavior as context.
2. Choose a shared achievable recovery target and a tolerance before looking at final test results. Choose operating points using development data only. Freeze all thresholds, gates and model versions.
3. Evaluate on untouched groups. Report actual recovery and wrong-action numerators, denominators, rates and paired differences. If recovery rates diverge beyond the declared tolerance, say so. Show the observed trade-off and avoid an equal-recovery superiority claim.
4. Quantify uncertainty using independent maneuver groups, for example by resampling paired groups together across policies. Do not treat overlapping windows as independent experiments. With very few groups, show raw outcomes and qualify uncertainty.
5. Inspect failures by cause, severity, maneuver, load, visibility and actuator margin. If the learned method only wins on one easy regime or by refusing difficult cases, narrow the conclusion.

**How I would explain a result in the viva** — Imagine two methods each recover 16 of 20 eligible losses. One unnecessarily reallocates in 6 of 40 non-loss episodes and the other in 2 of 40. The observed difference is 10 percentage points at the same observed recovery rate. These are invented teaching numbers. Real evidence still requires the paired episode outcomes, uncertainty and an explanation of which cases changed.

## 12. Verification ladder and traceability

| Stage | What runs | Minimum evidence to save |
|---|---|---|
| MIL | Executable model of controller, supervisor and simulated plant | Sign and unit checks, reference trajectories, fault overlays and feasible versus infeasible cases. |
| Component verification | Portable C against known input vectors | Test logs for reset, angle wrap, bounds, state transitions, validity, persistence, timeouts and override. |
| SIL | Host-compiled application C drives the PC plant | Same-input comparison to MIL with exact discrete event ticks, declared numeric tolerances and the first divergent sample. Also run independently closed loops. |
| PIL | STM32 runs the application core, exchanging measurements and commands with the PC plant | Trace both directions. Show a changed board decision changes the next simulated state. A serial echo or one-way replay is insufficient. |
| Sensor bench | Real camera or IMU on a controlled setup | Timestamped measurements, calibration, motion reference where available, dropout and latency characterization, stated limits. |
| Optional HIL | Integrated MCU firmware and relevant drivers interact with a verified real-time external plant through representative hardware interfaces | Timing budget, simulator overruns, physical I/O exercised, timed fault stimulus, observed response and target deadline results. |

Label lockstep PIL accurately. Bench sensor replay does not validate underwater recovery. The largest observed execution time applies to the tested conditions. It cannot establish a worst-case execution time bound. Never describe a planned demonstration as completed or imply an underwater deployment from simulation.

### Starter requirements and regression tests

| ID | Expected behavior | Evidence |
|---|---|---|
| R01 | On insufficient evidence, no new fault-specific reallocation is permitted. | From nominal, supply an ambiguous window and inspect the permission bit and issued commands. |
| R02 | An inhibit overrides even a fresh high-confidence diagnosis. | Assert inhibit during active recovery and verify the specified bench output and rearm behavior. |
| R03 | Expired evidence cannot keep recovery enabled indefinitely. | Stop updates, replay the last packet and test just before, at and beyond the timeout. |
| R04 | Every command respects the declared policy bounds. | Request both signs of infeasible moment, include lag and check every command and mode. |
| R05 | A sensor fault cannot directly authorize thruster recovery. | Inject gyro bias with valid, missing and misleading visual feedback. |
| R06 | The online algorithm is causal and independent of hidden labels. | Perturb future samples and hidden metadata without changing observable history. Compare current outputs. |
| R07 | Clock and preprocessing choices agree across implementations. | Score fixed windows in Python and C, including invalid vision, low excitation and threshold ties. |
| R08 | The board closes the feedback loop. | Trace the sensor packet, board decision, returned actuator command and resulting next state. |

For each test keep requirement ID, test ID, stage, commit, configuration, build ID, inputs, expected behavior, observed outputs, status and evidence path. Record any numerical tolerance and its rationale before comparing. Use same-input vectors for exact decision parity. For long closed-loop trajectories, small differences can accumulate, so additionally compare mission-level requirements.

## 13. Schedule and scope control

The dates below are planning targets in India, subject to the actual academic calendar. As of this snapshot, the first preparation weeks are already past. Start with the earliest missing evidence, even if the calendar suggests a later phase. Do not infer completion from elapsed time.

### Preparation target — usable baseline by 9 January 2027

| Target | Deliverable |
|---|---|
| By 19 December | Check the actual project state. Obtain the signed geometry, four matched traces, at least one feasible recovery, evidence of ambiguity and a useful distinguishing maneuver. Start board bring-up early. |
| 20–26 December | Integrate portable C in SIL with the PC plant. Exercise the diagnostic interface with classical rules and controlled stub results. Check stale evidence, infeasibility and inhibit. |
| 27 December–2 January | Close one board feedback loop. Generate seeded pilot episodes and compare common vectors on host and board. Separate computation time from transport delay. |
| 3–9 January | Freeze the passing simulator, baseline, features, group manifests and loader. Reproduce a reference run from a clean checkout and list any outstanding board evidence explicitly. |
| 10–14 January | Reserve for defects, repeat runs, guide review and backup. Avoid new features. |

The January handover should let me load versioned features, labels, masks and split IDs with one documented command. The first course-week job is to train logistic regression through that interface. If the board slips, preserve a reproducible host experiment and report the pending PIL test honestly.

### Planned dissertation period — 15 January to 6 May 2027

| Week | Focus and evidence |
|---|---|
| 1 · Jan 15–21 | Train the first model, save preprocessing and check a development confusion matrix. |
| 2 · Jan 22–28 | Audit leakage, timing, poor excitation, severity and missing vision. Review misclassified episodes. |
| 3 · Jan 29–Feb 4 | Calibrate scores, choose rejection rules and plot risk versus coverage. |
| 4 · Feb 5–11 | Implement all four variants and compare on common replay data. |
| 5 · Feb 12–18 | Close each policy around the plant. Record recovery and wrong actions. |
| 6 · Feb 19–25 | Stress model mismatch, varying loads, realistic delay and visual dropout. |
| 7 · Feb 26–Mar 4 | Process a timestamped physical camera–IMU or IMU recording and state what it verifies. |
| 8 · Mar 5–11 | Run vision and command-history ablations. Select the simplest defensible model. |
| 9 · Mar 12–18 | Port compact preprocessing and inference to C if feasible. Compare fixed scores and decisions. |
| 10 · Mar 19–25 | Integrate the selected model in SIL and inspect disagreements against reference vectors. |
| 11 · Mar 26–Apr 1 | Repeat closed-loop STM32 PIL. Profile timing, memory and deployment boundaries. |
| 12 · Apr 2–8 | Lock methods and evaluate the untouched test groups. Compute paired outcomes and uncertainty. |
| 13 · Apr 9–15 | Attempt HIL only with suitable timing and I/O. Otherwise strengthen PIL and sensor evidence. |
| 14 · Apr 16–22 | Investigate failure modes and regenerate headline results from saved configurations. |
| 15 · Apr 23–29 | Complete methods, results and limitations. Prepare a short reproducible demonstration. |
| 16 · Apr 30–May 6 | Rebuild figures from a clean checkout, finalize the dissertation and rehearse the viva. |

Write methods and capture evidence throughout. If time is short, defer full HIL, additional simulators, full 6-DOF coupling, extra models, dashboards and vehicle fabrication first. Protect a credible baseline, the four-policy comparison, data independence, causal measurement handling and at least one genuine target feedback demonstration where hardware permits.

### A1 reserve topic

A1 is predictive navigation integrity monitoring. It would use causal camera, IMU and estimator diagnostics to predict whether pose error will cross a declared limit sufficiently early for fallback. It requires an estimator, independent pose truth and reproducible degradation. Its baseline would be a reactive warning, with missed breaches, late alerts, useful lead time and nuisance alarms as outcomes.

Consider switching only if the primary experiment lacks useful recoverable cases or remains uninformative after a justified measurement or maneuver change, and the backup prerequisites are actually available. Switching to A1 will not fix a delayed STM32 flash. Do not merge both research questions into one dissertation.

## 14. Working with Claude, Codex and the repository

I want one source of truth and low repeated context cost. Use the latest explicit decisions for intent, the checked-out revision for implementation and actual logs for verification. A planning file can describe something that has never run. A previous assistant's recommendation is a proposal until adopted.

### Suggested repository organization

Adapt to an existing layout when one is supplied. The names below describe responsibilities and do not assert that these files exist.

| Path | What belongs there |
|---|---|
| README.md, STATUS.md | Scope, setup, shortest reproduction command, last verified milestone and next unmet check. |
| docs/ | Research question, requirements, architecture, interface contracts, decision log, guide feedback and traceability. |
| references/ | Bibliography, annotated paper matrix, source links, dataset permissions and permitted local copies. |
| config/ | Geometry, parameters, units, timing, scenario definitions, seeds and scoring specifications. |
| models/, simulation/ | Authoritative plant, healthy predictor, sensor models, scenario runner and MIL/SIL/PIL adapters. |
| firmware/ | Portable application logic, board and host ports, tests, build files and external dependencies. |
| ros2/ | Container setup, message definitions, thin orchestration and recording adapters. |
| data/, ml/ | Manifests, grouped splits, feature specification, training, calibration, inference export and parity tests. |
| tests/, experiments/, results/ | Regressions, frozen runs, raw evidence references, scripts and generated figures. |
| dissertation/ | Proposal, chapter drafts, figures, limitations, demonstration and viva notes. |

Keep large datasets, recordings and generated binaries in suitable versioned storage when needed. Record stable locations, checksums and reconstruction commands. A single source of truth means one authoritative manifest for every result. Avoid copying every large binary into Git.

### How to collaborate with me

- Begin with the specific question. Read the current status, relevant interface and affected files only. Avoid rescanning the entire repository or repeating the full dissertation plan on every turn.
- If I ask for an explanation, teach the physical intuition and show a small example before the implementation. If I ask for a change, identify the smallest useful deliverable and its acceptance test.
- If an assumption affects the scientific conclusion, tell me what changes under each plausible choice. For ordinary implementation details, choose a reversible default and state it.
- When proposing Simulink work, specify subsystem boundaries, block inputs and outputs, units, dimensions, sample times, initial conditions, solver choices and a verification plot.
- When writing code, give exact repository-relative paths, build or run commands, unit tests, expected behavior and failure symptoms. Only say a command passed if you actually observed the result.
- For a research paper, distinguish verified findings from your interpretation and proposed extensions. Give a DOI or stable link when available. Never invent references, datasets, measurements, supervisor approvals or novelty claims.
- At the end of substantive work, leave a short handover for the next Claude or Codex session. Avoid updating multiple overlapping planning documents for the same decision.

### Minimal handover template

    Date and revision
    Objective
    Files changed or inspected
    Decisions and assumptions
    Commands actually run and observed outcomes
    Evidence locations and limitations
    First remaining acceptance check
    Next action and expected result

## 15. Academic argument and starting references

The strongest candidate contribution is a controlled assessment of **when to authorize fault-specific recovery under ambiguous evidence**. The experiment combines limited sensing, a healthy reference, selective diagnosis, an explicit authority check and measurements of the action actually taken. Establish how this differs from prior work before writing a novelty claim.

| Starting reference | How to use it |
|---|---|
| [Fossen, Marine Craft Model](https://www.fossen.biz/html/marineCraftModel.html) | Derive the reduced plant and document which terms and coupling effects were omitted. |
| [Fault-Tolerant Hovering Control for an ROV Using a Diagnosis-Based Thrust Reallocation Strategy](https://doi.org/10.3390/jmse13122266) | Closely related ROV work using current and RPM information with experimentally tested fault-specific compensation. Compare its sensing and validation with this limited-sensor design. |
| [Geifman and El-Yaniv, Selective Classification for Deep Neural Networks](https://papers.neurips.cc/paper/2017/hash/4a8423d5e91fda00bb7e46540e2b0cf1-Abstract.html) | Starting point for rejection, coverage and selective risk. Do not transfer neural-network benchmark guarantees to this controller. |
| [Nereid firmware architecture](https://github.com/goldr0g3r/nereid-rov/blob/main/docs/software/firmware_architecture.md) and [thruster allocation design](https://github.com/goldr0g3r/nereid-rov/blob/main/docs/controls/thruster_allocation.md) | Project engineering references. Verify the exact revision before reuse and distinguish software documentation from research literature. |

For the literature matrix record the vehicle, retained axes, fault type, competing disturbances, sensor requirements, use of privileged signals, diagnostic baseline, rejection mechanism, recovery policy, embedded target, evaluation unit, physical validation and limits. Look actively for a paper that already answers the same question. A strong negative or replication result can still be useful.

### Possible thesis structure

1. **Introduction** — explain the ambiguous turn response, cost of a wrong intervention, research question and scope.
2. **Related work** — compare fault isolation, fault-tolerant allocation, visual rotation estimation, selective classification and embedded evaluation.
3. **System and assumptions** — derive the yaw model, sensor model, predictor, control law, feasible envelope and supervisor.
4. **Learning and experimental method** — document labels, features, baselines, calibration, splits, scenarios, ablations and frozen metrics.
5. **Implementation and verification** — show portable C, timing, deployment boundaries and evidence from each actual test stage.
6. **Results** — present matched recovery and false actions first, then uncertainty, failure cases, visual ablation and embedded cost.
7. **Limits and future work** — address identifiability, simulation bias, unmeasured parameters, physical validation and possible extensions to other extreme environments.

The minimum figure set is a system boundary diagram, a signed thruster sketch, matched-case telemetry, a feasibility envelope, risk versus coverage, wrong actions versus recovery, one successful and one failed closed-loop example, a vision ablation and a board timing summary if measured. Avoid implying publication acceptance or direct transfer to space robotics.

## 16. First useful session

If I start a chat without a narrower task, help me establish whether this experiment is viable. Check for an existing parameter sheet, plant, heading source, four matched traces, host build and board heartbeat. If no files are available, begin with an explicitly assumed two-thruster geometry, one sign calculation and the smallest yaw simulation plan. Mark any assumed values so they can be replaced.

The first useful output is one figure or reproducible figure specification that answers three questions.

1. When do a healthy load and an actuator loss produce similar observations?
2. Which command change or independent measurement adds evidence, and when does uncertainty remain?
3. Under the same scenario, does a feasible reallocation improve true heading enough to justify the risk of making the wrong decision?

If the experiment cannot answer those questions, identify the missing evidence before increasing model complexity. If the evidence already exists, move directly to the next unverified acceptance check.

---

**Planning material synthesized for this brief** — the November 2026 A2+B5 project brief, fault-diagnosis model specification and preparation plan, the later decision to separate the dissertation from Nereid, the December 13 Fossen plant diagram and the December 16 functional architecture. These are design inputs. Only reproducible runs and observed measurements establish implementation results.
