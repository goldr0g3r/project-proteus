# Concept of Operations (ConOps)
Version 0.1 · 17 Dec 2026 · Describes the *simulated and bench* system; no in-water operation is planned or implied.

## 1. Operational context
A small observation-class ROV holds or changes heading on operator command. It has two horizontal thrusters that produce yaw moment (port, starboard), an IMU (gyro), and a camera that can view a textured scene or target. There is no DVL, sonar, motor current or RPM feedback. A tether or current may apply an unknown yaw moment.

## 2. Users and actors
| Actor | Interacts by |
|---|---|
| Operator | Sets heading reference, arms/disarms, asserts inhibit, acknowledges degraded modes |
| A2 supervisor (embedded) | Owns propulsion permission and final commands |
| B5 diagnostic (PC first) | Publishes cause estimate or INSUFFICIENT_EVIDENCE |
| Researcher | Defines scenarios, injects hidden faults in simulation, evaluates offline |

## 3. Modes (A2)
| Mode | Meaning |
|---|---|
| DISARMED / INHIBIT | Propulsion withheld; configured safe command output |
| NOMINAL | Nominal bounded allocation |
| RECOVERY_REALLOC | Bounded reallocation away from the named suspect thruster |
| DEGRADED_LIMITED | Demand limited because authority is inadequate or unknown |
| FALLBACK | Critical feedback lost/stale/inconsistent; predefined fallback command |

## 4. Operational scenarios
| ID | Situation | Expected system behaviour |
|---|---|---|
| OS-1 | Healthy, calm: hold heading, turn, reverse | NOMINAL throughout; no fault permission |
| OS-2 | Healthy + tether/current yaw load | Tracking degrades; B5 should report HEALTHY or abstain; **no reallocation** |
| OS-3 | Named thruster progressively loses effectiveness | B5 detects after enough excitation; A2 permits bounded reallocation if conservative authority suffices; heading recovered |
| OS-4 | Thruster loss with too little remaining authority | DEGRADED_LIMITED; log inability to meet manoeuvre |
| OS-5 | Gyro bias step or ramp, healthy thrusters | Gyro–vision disagreement; **no thruster-loss policy**; degrade/request operator if heading can't be trusted |
| OS-6 | Camera invalid / occluded during OS-5 | No silent zero rate; abstain; A2 relies on validity flags |
| OS-7 | Diagnostic stream stops or goes stale | Prior permission expires per transition rule; nominal only while feedback trusted |
| OS-8 | Operator inhibit during active recovery | Immediate inhibit, bypassing persistence; defined rearm |

## 5. What "good" looks like
Few unnecessary reallocations on healthy-load and gyro-bias episodes, while recovering heading on recoverable losses about as often as the comparison method. Clear logs explaining each mode change.

## 6. Out of operational scope
Position keeping, depth control, multi-thruster simultaneous faults, autonomy beyond heading, real underwater deployment.
