# Task 1 on the robot: computed torque, procedure log

Dates: 2026-12-06 (runs 15:35 to 19:16).

**Files:**
- Script: `skate_project2/code/problem_1_robot.m`
- Data: `skate_project2/data/robot_task1_<tag>_<stopFlag>_<stamp>.mat`, plus a `.log` console log per run
- Figures: `report/figures/task1_robot/<tag>/`

**Task (spec 4.6):**
- Start from q(0) = [0.1 0.1 0.1 0] and go to q_d = [0.50 −0.35 0.30 0.15] rad.
- q̇_d = q̈_d = 0, T_f = 10 s.
- The torque is saturated at tau_max.

All numbers below were read from the saved `.mat` files. Run IDs are the time stamps (HHMMSS).

---

## Current best: run 191601

**Gains and settings:**

| Item | Value |
|---|---|
| Kp | diag([25 100 300 50]) |
| Kd | diag([4 10 10 25]) |
| tau_max | 1.5 N·m |
| Ts | 0.01 s (mean dt 10.0 ms) |
| Model | 16:55 identification |
| Viscous friction compensation (pf_ctrl) | 0 |
| Coulomb compensation | F̂c·tanh(e/e0), F̂c = [0.01 0.17 0.13 0.08] N·m, e0 = 0.01 rad |

**Results:**

| Joint | 1 | 2 | 3 | 4 |
|---|---|---|---|---|
| Final error [rad] | −0.0001 | 0.0028 | 0.0039 | 0.0058 |
| RMSE, whole run [rad] | 0.0507 | 0.0540 | 0.0193 | 0.0188 |
| RMSE after 1 s [rad] | 0.0010 | 0.0030 | 0.0042 | 0.0058 |
| Time to reach \|e\| < 0.02 rad [s] | 0.53 | 0.76 | 0.52 | 0.33 |
| Overshoot | 0.002 rad (0%) | 0.070 rad (15%) | 0.018 rad (10%) | 0 |
| Peak \|τ\| [N·m] | 0.21 | 1.10 | 0.63 | 0.12 |

- No sample hit the saturation.
- There is no hunting or buzz: q̇ is exactly 0 after 3 s.
- The residual error ripple is 0.0015 rad, which is one encoder count (0.088°).

---

## 1. Setup and infrastructure

1. **Script structure.**
   - The arm moves to q(0) in position mode (3 s move), then switches to current mode.
   - Each sample is timed: read, compute the control, send the current, then busy-wait to Ts. The read is inside the timed sample, so `dt` is the true period.
   - The torque is converted to current with `torque_to_current`, then to mA.
   - Safety stops:
     - joint limits minus a 10° margin
     - \|e\| > 1 rad
     - non-finite readings
   - Every run is saved, whatever happened, together with its console log.
   - Plots show desired vs measured only. The sim overlay for spec 4.7 is still to be added.
2. **Sample time.**
   - The first runs (Ts = 0.04) actually looped at about 48 ms. The USB-serial `latency_timer` was 16 ms, and each loop does about three bus transactions.
   - Setting it to 1 ms gives a mean dt of 10.0 ms, so Ts = 0.01 is used everywhere (sim, robot, sysID).
   - The setting resets when the adapter is replugged. The adapter can also re-enumerate (ttyUSB1 → ttyUSB3).
3. **Model.**
   - The system ID was re-run at a true Ts = 0.01. The 16:55 identification is now in `code/identification_result.mat`:
     - m = 0.066/0.144/0.189/0.001
     - fv = 0.008/0.324/0.158/0.024
     - validation R² = [0.744 0.831 0.826 0.713]
   - Model used by each run (checked from the saved `p`):

     | Runs | Model |
     |---|---|
     | 153543–172349 (except 162458) | 15:21 run-2 model |
     | 162458 | 16:19 model |
     | 174814 onward | 16:55 model |

   - At q_d, M̂ has diagonal [0.0152 0.0132 0.0072 0.00077] and a smallest eigenvalue of about 6e-5. It is small and nearly singular in the joint 3–4 direction.
4. **Viscous friction compensation is off** (`pf_ctrl = 0`). The identified fv2 = 0.32 and fv3 = 0.16 are larger than the controller damping M̂ii·Kd, so compensating them made joint 3 run away.
5. **End-of-run safety (after the crash at about 17:50).**
   - What happened: the last current command stayed applied while the script waited at the "Run complete" prompt. Joint 1 carries no gravity, so the ±0.17 N·m left over from its 7.7 Hz oscillation spun the base.
   - Fix, right after the loop:
     - Joint 1 gets 0 current, and joints 2–4 get G(q) at the last valid reading.
     - `stop_robot` then switches to position mode at the present position.
     - `stop_robot` retries the reading, because a failed bulk read returns zeros (−180°).

---

## 2. Run chronology

### Phase A: Ts 0.04, uniform gains, 15:21 model

| Run | Kp | Kd | Final e | Outcome |
|---|---|---|---|---|
| 153543, 154058 | 9 I | 6 I | e3 ≈ 0.97 | Error-limit stop after about 1 s; the loop actually ran at 40–48 ms |
| 155027 | 4 I | 4 I | e3 ≈ 0.95 | Error-limit stop |
| 155256 | 4 I | 4 I | [0.14 −0.51 0.32 0.18] | Completed, nothing moved enough |
| 155649 | 25 I | [10 10 12.6 12.6] | [−0.02 −0.32 0.24 0.17] | Joint 1 OK; joints 2–4 stuck on stiction |

Root cause found: the 48 ms loop (latency timer). After the fix, dt is 10.0 ms from 162458 onward.

### Phase B: Ts 0.01, uniform or near-uniform gains, no friction model

| Run | Kp | Kd | Final e | Outcome |
|---|---|---|---|---|
| 162458 | 25 I | [10 10 12.6 12.6] | [−0.07 −0.31 0.22 0.25] | Stalled on joints 2–4 |
| 170109, 170525 | 25 I | same | [0.05 −0.41 0.21 0.16] | Stalled (tau_max 2 and 3 give the same result) |
| 170957 | 30 I | 20 I | [−0.01 −0.35 0.18 0.25] | Joint 1 oscillated at about 7.6 Hz (lagged velocity × Kd) |
| 171220, 171250 | 30 I | 11 I | e1 ≈ 0.39 | Joint 1 did not move for the whole run |
| 171429 | 30 I | 11 I | [0.03 −0.40 0.21 0.16] | Stalled |
| 171608–172349 | [30 64–81 64–81 64] | [11 16–18 16–18 16] | e2 −0.25 to −0.29, e3 ≈ 0.19 | Stalled; the user found gains above about 81 "too much" |
| 174814 (16:55 model) | 25 I | 10 I | [−0.01 −0.31 0.21 0.23] | Joint 1 buzz (q̇1 std 0.65 rad/s late in the run); led to the crash above |
| 175349 | 25 I | [4 10 10 10] | e4 = 0.71 | Joint 4 drifted away |
| 175638 | [30 25 25 25] | [4 10 10 10] | [0.005 −0.45 0.22 0.18] | Joint 1 solved (Kd1 = 4); joints 2–4 stall |

Lessons from this phase:
- **Joint 1 buzz limit.** Joint 1 oscillates at 7–8 Hz when the damping torque M̂11·Kd1 > ~0.06 N·m·s/rad, so Kd1 = 4. Joints 2 and 3 have the same limit at about 0.13 (Kd2 = Kd3 ≲ 10).
- **Stiction stall band.** A joint stops wherever its PD torque falls below static friction: \|e\| ≤ τs,i / (M̂ii·Kp,ii). Static friction is about [0.01 0.17 0.13 0.05] N·m. With Kp = 25 the bands are about [0.03 0.5 0.7 2.6] rad, so joints 2–4 can stop anywhere.
- **Inertial coupling.** With a diagonal Kp, the PD torque M̂·Kp·e couples the joints through M̂23 and M̂24. Joint 2's error pushes joints 3 and 4 the wrong way, so both stalled with opposite errors.

### Phase C: raise Kp on joints 2 and 3

| Run | Kp | Kd | Final e | Outcome |
|---|---|---|---|---|
| 175849 | [30 81 25 25] | [4 18 10 10] | [0.005 −0.19 0.29 0.19] | Joint 2 better, joint 3 worse (coupling) |
| 180030 | [30 81 81 25] | [4 18 18 10] | [0.008 −0.24 0.22 0.17] | Stalled |
| 180305 | [30 250 300 25] | [4 18 18 10] | — | Joint-limit stop at 0.38 s |
| 180701 | [30 80 80 50] | [4 17.9 17.9 14.1] | [0.02 −0.24 0.21 0.17] | Stalled |
| 180954 | [30 150 180 25] | [4 18 18 10] | [0.01 −0.13 0.20 0.16] | Stalled |

### Phase D: decoupled joint stiffness, no friction model

Method: choose a stiffness K_joint [N·m/rad] per motor, about stiction divided by the target error, and set Kp = M̂(q_d)⁻¹·K_joint. The PD torque M̂·Kp·e is then ≈ K_joint·e, with no coupling. Kd stays diagonal: a matrix Kd = M̂⁻¹D would need about 500 rad/s along M̂'s weak direction and is unstable at Ts = 0.01.

| Run | Kp form | Kd | Final e | Outcome |
|---|---|---|---|---|
| 181435 | full M̂⁻¹K, K = [0.45 2.5 2 0.5] | [4 18 18 10] | [−0.003 −0.10 −0.007 0.05] | Joints 2 and 3 oscillated at 7.9 Hz once moving (Kd 18 above the buzz limit) |
| 181630 | same K | [4 10 10 10] | [0.02 −0.003 0.065 0.11] | No buzz; joints 3 and 4 short |
| 182009 | full, K = [0.45 2.5 4 1.5] | [4 10 10 10] | [0.015 −0.031 −0.004 0.018] | First run with all joints within 0.03 rad, settled by ~0.7 s |
| 182839 | diagonal diag(K)/diag(M̂) ≈ [30 190 557 1948], tau_max 0.8 | [4 10 10 10] | [0.014 −0.023 0.004 0.023] | Chosen at the time; then dropped by the user ("too huge") |
| 183053 | same | [4 10 14 10] | [0.012 −0.036 −0.013 0.033] | Worse |
| 183408–184251 | [30 190 557 1000–2000], tau_max 0.5–3 | [4 10 10 10] | varies | tau_max 0.5 (184009): joint 2 cannot hold gravity, e2 = −0.50 |
| 184501–184808 | Kp4 4000/1500, Kp2 100–190 | [4 10 10 25] | e4 down to 0.004 | Kd4 = 25 introduced for joint 4 |
| 184902 | [30 100 300 300] | [4 10 10 25] | [0.005 −0.33 0.15 0.14] | Moderate gains alone stall again |

Conclusion: without a friction model, accuracy needed joint-4 Kp in the thousands. That is impractical, and the user rejected the large-gain set.

### Phase E: Coulomb friction compensation (current method)

Method:
- Add τ_f = F̂c ⊙ tanh(e/e0) after the computed-torque law, then saturate.
- Fitting F̂c:
  - Fitted F̂c·tanh(q̇/0.02) to the sysID residual τ − (M̂q̈ + Ĉq̇ + Ĝ), which gave Coulomb ≈ [0.03 0.18 0.14 0.04] N·m.
  - With the Coulomb term in the fit, the fitted viscous fv2 and fv3 drop to about 0. So the identified "viscous" friction was mostly Coulomb friction.
  - Values used:
    - joint 1: its rest stiction, 0.01
    - joint 2: 0.17
    - joint 3: 0.13
    - joint 4: 0.08. Raised from 0.04 because the model's G4 is about 0.03 N·m too large and joint 4 stuck at e4 = 0.16.
- **Direction from the error only.** This pushes toward the set point, also from standstill. With the direction taken from q̇ + λe, the compensation cancelled the friction during the motion, and joints 2 and 3 hunted at about 2 Hz, ±0.1 rad.

| Run | Kp | tau_max | F̂c / e0 | Final e | Outcome |
|---|---|---|---|---|---|
| 190502 | [30 100 300 300] | 1.5 | Fc4 0.04, direction q̇+λe | [−0.005 −0.10 0.02 0.16] | Joints 2 and 3 hunted at about 2 Hz; joint 4 stuck |
| 190625 | [25 10 50 50] | 1.5 | final F̂c, e0 0.02 | [0.002 −0.20 0.14 0.001] | Kp2 too low: joints 2 and 3 stalled through coupling |
| 190838 | [25 100 300 50] | 1.5 | e0 0.02 | [0.0015 0.0013 0.0085 0.0104] | Accurate, no hunting |
| 191419 | [25 100 300 50] | 0.8 | e0 0.01 | [−0.0001 0.0043 0.0131 0.0058] | Worse: joint 2 saturated 1.9% of the time, joint 3/4 overshoot 21/20%, e3 0.013 |
| **191601** | [25 100 300 50] | 1.5 | e0 0.01 | **[−0.0001 0.0028 0.0039 0.0058]** | **Best** |

Comparison of the last two runs with e0 = 0.01 (Kd = [4 10 10 25] in all three runs):

| Metric | 190838 (e0 0.02) | 191419 (tau_max 0.8) | 191601 (tau_max 1.5) |
|---|---|---|---|
| Overshoot, joints 2 / 3 / 4 | 14% / 10% / 0 | 12% / 21% / 20% | 15% / 10% / 0 |
| RMSE in the first 1 s [rad] | [0.160 0.168 0.059 0.058] | [0.159 0.212 0.079 0.062] | [0.161 0.171 0.060 0.057] |
| RMSE after 1 s [rad] | [0.0015 0.0024 0.0086 0.0104] | [0.0007 0.0043 0.0131 0.0055] | [0.0010 0.0030 0.0042 0.0058] |

Why each change worked or not:
- **e0 0.02 → 0.01** halved the residuals on joints 3 and 4. In run 190838, joint 3 stopped where the total push 2.16·0.0085 + 0.13·tanh(0.42) ≈ 0.07 N·m was below its 0.13 N·m stiction. A narrower tanh reaches full F̂c closer to the target. It did not cause ticking or hunting.
- **tau_max 1.5 → 0.8 did not help.** Joint 2's initial demand (about 1.1 N·m) was clipped. Joint 2 then moved more slowly while joint 3 was already moving, and the coupling gave joints 3 and 4 more overshoot. tau_max 1.5 is kept; no sample saturates at 1.5.

---

## 3. What the current gains mean

- **Motor stiffness** M̂ii·Kp,ii ≈ [0.38 1.32 2.16 0.04] N·m/rad.
  - Joints 2 and 3 get enough stiffness to beat coupling.
  - Joint 4 relies on F̂c4 (its stiffness alone is far below its 0.05 N·m stiction).
- **Damping** M̂ii·Kd,ii ≈ [0.061 0.13 0.072 0.019] N·m·s/rad, at or below the 7–8 Hz buzz limits found on the robot.
- **Remaining limits:**
  - Joint 2's 15% overshoot comes from the initial transient (peak q̇2 2.7 rad/s).
  - Joints 3 and 4 settle within about 4–6 mrad, a few encoder counts.

## 4. Things tried and rejected (by the user or by results)

- Integral action. Ruled out by the user.
- Full-matrix Kp = M̂⁻¹K, and the large diagonal set [30 190 557 1948]. Rejected as "too huge".
- Smooth quintic reference. Rejected ("Nope"); the step set point is kept.
- Model change (larger masses or inertias): CAD gravity is about 1.7× the measured gravity, so it would break G.
- Kd ≥ 18 on joints 2 and 3, or Kd1 > 4. These buzz at 7–8 Hz.
- Viscous friction compensation from the identified fv. Joint 3 ran away.
- Friction direction from q̇ + λe. Hunting at about 2 Hz.
- tau_max 0.8 (with the friction model). More overshoot on joints 3 and 4.

## 5. Open items for Task 1

- **Sim overlay for spec 4.7.** `problem_1.m` still has Kp 225 / Kd 30 and no friction model. For an overlay it needs:
  - the robot gains
  - plant substeps (the 16:55 model diverges with a single RK4 step: fv4/M_min ≈ 670 rad/s)
  - a decision on how the friction term is represented in the sim
- **tau_max comment.** The comment at `problem_1_robot.m:30` says "about 1.7 A". Check it against `torque_to_current(1.5)`.
- **Report discussion:**
  - stall band τs/(M̂ii·Kp,ii)
  - coupling through M̂23 and M̂24
  - buzz limit M̂ii·Kd vs velocity lag
  - friction fit (fv was mostly Coulomb)
  - why error-direction compensation
  - Kp-25 run (174814 or 175638) as the "no friction model" baseline
