# Research Proposal (working draft)
Version 0.1 · 17 Dec 2026 · Not yet submitted or approved

## 1. Problem
An ROV turning more slowly than expected may have (a) a weakened thruster, (b) a healthy thruster pushing against a current/tether load, or (c) a gyro reporting the wrong rate. A system that assumes (a) every time will reallocate thrust on healthy hardware; one that waits too long misses recoverable faults. The cost that matters is the **action taken**, not the classification accuracy.

Simplified instantaneous intuition. If the suspect thruster should give moment q, has effectiveness a and an external moment d acts:

    discrepancy = (a − 1)·q + d          [N·m]

With q = +1 N·m, a 40 % loss (a = 0.6, d = 0) and a healthy thruster with d = −0.4 N·m both give −0.4 N·m. Reverse the command (q = −1 N·m) and they differ (+0.4 vs −0.4). Excitation can separate the causes; a constant load with no command variation cannot. The real vehicle only sees this through inertia, damping, actuator lag and sensor delay.

## 2. Research question and hypotheses
**RQ.** At comparable successful recovery rates on independently defined recoverable faults, does L-A make fewer wrong reallocations than C-A?

- H1: L-A wrong-reallocation rate < C-A at matched recovery (within declared tolerance).
- H2: Abstention reduces wrong reallocations for both methods (C-A vs C-F, L-A vs L-F) at a recovery cost that is quantified.
- H3: Independent visual yaw rate reduces gyro-bias-induced wrong reallocations (vision ablation).

Each hypothesis may be rejected. "No significant difference" with honest uncertainty is a valid result.

## 3. Sub-questions (feasibility gates)
1. When do a healthy load and an actuator loss look alike, and for how long?
2. Which command change or independent measurement adds evidence?
3. Does a feasible reallocation improve true heading enough to justify the risk of being wrong?

## 4. Method summary
Reduced Fossen yaw plant (Simulink) → healthy predictor from issued commands → causal 2 s / 20 Hz window → 8 features → classical rules or multinomial logistic regression, each forced or selective → A2 supervisor (portable C) → closed-loop matched episodes → wrong-reallocation vs recovery trade-off, paired group-level uncertainty. Verification ladder MIL → SIL → PIL (→ HIL).

## 5. Literature review plan and gap identification
Do not claim a gap until the review supports it. Build `references/literature_matrix.csv` with: vehicle, axes, fault type, competing disturbances, sensors, privileged signals used, diagnostic baseline, rejection mechanism, recovery policy, embedded target, evaluation unit, physical validation, limits.

Search themes: ROV/AUV thruster fault detection and isolation; fault-tolerant control allocation; disturbance vs fault discrimination; gyro fault detection with visual/vision-aided rate; selective classification / reject option and calibration; evaluating diagnosis by downstream action.

Starting references (verified links from the context brief; not yet read in this repo):
- Fossen, Marine Craft Model: https://www.fossen.biz/html/marineCraftModel.html
- Fault-Tolerant Hovering Control for an ROV Using a Diagnosis-Based Thrust Reallocation Strategy, JMSE: https://doi.org/10.3390/jmse13122266
- Geifman & El-Yaniv, Selective Classification for Deep Neural Networks, NeurIPS 2017.

**Candidate contribution (to be tested against literature):** a controlled, matched closed-loop assessment of *authorizing* fault-specific recovery under ambiguous limited-sensor evidence, scored by actions taken rather than labels. Actively look for a paper that already does this.

## 6. Expected outputs
Dissertation; reproducible repo; feasibility and comparison figures; possible workshop/conference paper if results warrant (no acceptance implied).

## 7. Open items before submission
Guide name and approval, official deadlines and format, whether the CV specialization imposes a formal requirement on the vision work.
