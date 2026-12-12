# Demo prep — RBE 502 Project 2 (OpenManipulator-X)

Grading: 40 pts robot errors (Task 1 + Task 2, 20 each, one re-run allowed, better run kept; unstable /
joint-limit / safety stop = 0), 60 pts individual (3 questions x 20: code, theory, results; correct,
complete, and **show where it happens in the code**). Every member must explain every file, bonus included.

---

## 1. Before the slot (5 min, do not skip)

| Step | Command / action | Why |
|---|---|---|
| Find the port | `ls /dev/ttyUSB*` | It moved between ttyUSB0 and ttyUSB1 before |
| Latency to 1 ms | `echo 1 \| sudo tee /sys/bus/usb-serial/devices/ttyUSBn/latency_timer` then `cat` it → `1` | Resets to 16 on every replug. At 16 ms the loop runs ~20 Hz and Task 1 oscillated ±30° into a joint limit |
| Fresh MATLAB state | `clear all` | MATLAB ran a stale cached `plot_bonus_3_robot` once |
| Power + clear space | Robot power supply on, nothing within reach of the arm | Joint-limit stop = 0 points |
| Folder | `cd .../skate_project2/code` | Scripts add their own paths |

## 2. Run of show (6 min)

1. **Task 1**: `problem_1_robot` → support the arm, Enter → arm goes to q(0) (position mode, 3 s), then switches to current mode holding G(q0) and runs 10 s.
   Then `plot_problem_1_robot` → prints the table, opens the error plot.
2. **Task 2**: `problem_2_robot` → same flow. Then `plot_problem_2_robot`.
3. **Bonus**: open the report PDF Figs. 7–10 (Bonus 3 sim + robot) and the Bonus 1/2 sim figures (`report/figures/bonus1`, `bonus2`). Optional live: `bonus_3_robot` (20 s, follow the beeps: push −z, release, push x, release, push y, release).

**Expected printout (best runs so far)**

| Joint | T1 RMSE | T1 final | T2 RMSE | T2 final |
|---|---|---|---|---|
| 1 | 0.0592 | −0.0001 | 0.0587 | −0.0001 |
| 2 | 0.0554 | −0.0003 | 0.0520 | −0.0003 |
| 3 | 0.0267 | +0.0070 | 0.0241 | +0.0024 |
| 4 | 0.0217 | +0.0073 | 0.0209 | +0.0043 |

First line must read `1000 samples, t = 9.99 s`; fewer samples = the run stopped.

**If something goes wrong**

| Symptom | Cause | Action |
|---|---|---|
| Arm buzzes / oscillates, log shows dt ≈ 0.05 s | latency_timer back to 16 | Stop, set latency, use the re-run |
| `Robot()` error at start | port/power | check `ls /dev/ttyUSB*`, replug, set latency again |
| Stops with `joint_limit` / `error_limit` | safety guards (10° margin, \|e\| > 1 rad) | re-run once; check q(0) printed in the log |
| Joint 3 ends ~5–20 mrad short | static friction dead band (expected) | not a fault, explain eq. (31) |

---

## 3. Code questions — where things happen

| Question | Answer | File:line |
|---|---|---|
| Where is the CTC law? | `acc_des = qdd_d + Kd ė + Kp e`, `tau = M·acc_des + C q̇ + G + Fv q̇` | `inverse_controller.m:10,13` |
| Where is the error computed (sign)? | e = q_d − q | `inverse_controller.m:6`, robot `problem_1_robot.m:129` |
| Where are the robot gains? | ζ, ω_n → Kp = ω², Kd = 2ζω | `problem_1_robot.m:23-32` (same in `problem_2_robot.m`) |
| Friction compensation on robot? | half viscous `pf_ctrl = 0.5*pf` inside the law + Coulomb `Fc_hat.*tanh(e/e0)` | `problem_1_robot.m:30-36, 138`; `problem_2_robot.m:159` |
| Torque → current | I = 0.57·τ (A per N·m), `current_to_torque` is the inverse | `torque_to_current.m`, `current_to_torque.m` |
| How is the loop timed? | `tic`/`toc` busy-wait to Ts = 0.01 s; dt logged | `problem_1_robot.m` loop (`while toc(tloop) < t_sample`) |
| Start-up | position mode to q(0), then current mode with G(q0) so the arm doesn't drop | `problem_1_robot.m:95-96` |
| Safety | τ saturated ±1.5 N·m; stop at 10° from limit or \|e\| > 1 rad | `problem_1_robot.m:47-48`, loop |
| Robust term | ξ = [e; ė], z = Q(5:8,:)ξ (= DᵀQξ), w = ρz/‖z‖ or ρz/ε inside the layer | `robust_controller.m:16-28` |
| Lyapunov Q | solves HᵀQ + QH = −P with `kron` (no toolbox) | `problem_2.m:61-63`, `problem_2_robot.m:44-46` |
| ρ, ε | ρ = 16.3; ε = 8.7e-4 (sim), 0.0075 (robot), checked against the Jury bound | `problem_2.m:54-55`; `problem_2_robot.m:47-57` |
| Simulator | RK4, torque held over the sample (ZOH); q̈ = M⁻¹(τ − Cq̇ − G − Fv q̇ + Jpᵀf_ext) | `rk4_step.m:7-32` |
| Model | `load_model` → p (geometry + 16 inertial) and pf (viscous) from `identification_result.mat` | `load_model.m` |
| Error printout | RMSE = sqrt(mean(e²)) over all 1000 samples; final = e(:,end) | `plot_problem_1_robot.m:34-39` |
| Bonus 1 workspace CTC | M̃ = J⁻ᵀMJ⁻¹, C̃ = J⁻ᵀ(C − MJ⁻¹J̇)J⁻¹, Ñ = J⁻ᵀ(G + Fv q̇); F = M̃(ẍd + Kdė + Kpe) + C̃ẋ + Ñ; τ = JᵀF | `workspace_controller.m:22-27` |
| Analytic Jacobian | rows 1–3 = ∂p/∂q, row 4 = [0 1 1 1] (ϕ = q2+q3+q4) | `analytic_jacobian.m` |
| Bonus 2 admittance | outer: Md(p̈c − p̈d) + Dd(ṗc − ṗd) + Kd(pc − pd) = f_ext (Md = I, Dd = 20I, Kd = 100I), symplectic Euler; inner: workspace CTC tracks pc and cancels Jpᵀf_ext | `admittance_controller.m:10,21,24-25`; `bonus_2.m:15` |
| Bonus 3 impedance | F = M̃ẍd + C̃ẋd + Ñ + Dė + Ke; τ = JᵀF; no f_ext used | `impedance_controller.m:25-38` |
| Bonus 3 robot force estimate | f̂ = J⁻ᵀ(G + τ_c − τ̂) | `plot_bonus_3_robot.m` (loop over k) |

---

## 4. Theory questions — short answers

**Task 1, computed torque.** τ = M(q)y + n, n = Cq̇ + G + Fv q̇ → M(q̈ − y) = 0 → q̈ = y (double integrator).
y = q̈d + Kd ė + Kp e → **ë + Kd ė + Kp e = 0**, decoupled, ω_n = √kp, ζ = kd/(2√kp).
Lyapunov: V = ½ėᵀė + ½eᵀKp e, V̇ = ėᵀ(ë + Kp e) = −ėᵀKd ė ≤ 0 (only semidefinite).
**LaSalle**: V̇ = 0 ⇒ ė ≡ 0 ⇒ ë ≡ 0 ⇒ Kp e = 0 ⇒ e = 0. Globally asymptotically stable.
Assumes perfect model; any mismatch leaves a residual (that is why Task 2 exists).

**Task 2, robust (Siciliano 8.5.3).** Use the model estimate: τ = M̂y + n̂. Then q̈ = y − η,
η = (I − M⁻¹M̂)y − M⁻¹ñ (uncertainty). Error state ξ = [e; ė]: **ξ̇ = Hξ + D(η − w)**, H = [0 I; −Kp −Kd], D = [0; I].
V = ξᵀQξ with HᵀQ + QH = −P: V̇ = −ξᵀPξ + 2zᵀ(η − w), z = DᵀQξ.
Choose w = ρ z/‖z‖ with ρ ≥ ‖η‖: 2zᵀη − 2ρ‖z‖ ≤ 0 ⇒ V̇ ≤ −ξᵀPξ < 0.
Assumptions: (8.72) q̈d bounded (Q_M = 0, set point), (8.73) ‖I − M⁻¹M̂‖ ≤ α < 1, (8.74) ‖ñ‖ ≤ Φ, (8.75) M bounded.
ρ from (8.87): ρ ≥ α/(1−α)·‖Kp e0‖; with M = 2M̂ (δ = 1) → α = 0.5 → ρ = 25·0.652 = **16.3**.
**Boundary layer** ε: the unit vector chatters; inside ‖z‖ < ε, w = ρz/ε (linear, high gain).
Cost: no exact convergence, only uniform ultimate boundedness. ε chosen above the Jury bound
ε ≥ ρ q22 Ts/(1 − kd Ts) so the sampled in-layer loop does not ring.

**Why the gains changed on the robot.**
- Coulomb friction dominates the residual; without F̂c tanh(e/e0) both controllers stall up to 0.27 rad off.
- Full viscous compensation on joint 2: f_v2/M̂22 = 13.4 > kd = 11 → effective damping kd − f_v/M̂ < 0 → runaway to the joint limit. Half compensation keeps ζ_eff > 0: ζ_eff = (kd − s_v f_v/M̂ii)/(2ω_n).
- Joint 3 offset = static-friction dead band of PD: |e3| ≲ (Fs − F̂c3)/(M̂33 kp3), M̂33 = 0.0071 → raise kp3 (ω_n3 = 8.9) to shrink it.
- tanh(e/e0) uses the error sign, not velocity, so it acts from standstill (velocity sign made joints 2–3 hunt at ~2 Hz).

**System ID.** Multi-sine excitation; same 2nd-order Butterworth (50 rad/s) forward-backward on q, q̇, τ
(zero phase, keeps both sides consistent because the model is linear in θ); acceleration by central difference;
bounded least squares (convex because linear in θ); validated on a separate data set (R² 0.55–0.81).
USB latency bug: 16 ms made samples 0.086 s instead of 0.04 s → accelerations 2.15× too big → inertias too small.

**Bonus 1, workspace.** M̃ẍ + C̃ẋ + Ñ = F, τ = JaᵀF. Workspace CTC → ë + Kd ė + Kp e = 0, same Lyapunov/LaSalle.
Singular when **det Ja = a2 (a1 sin q3 + d2 cos q3) · A = 0**:
(i) A = a1 c2 + d2 s2 + a2 c23 + ℓe c234 = 0 → end effector on the base axis (q1 has no effect);
(ii) a1 sin q3 + d2 cos q3 = 0 → q3 ≈ −79.4° (or 100.6°): links 2 and 3 aligned (elbow stretched/folded).
Law needs Ja⁻¹ → undefined there. Joint-space CTC can't track xd(t) without inverse kinematics because it needs q_d(t).

**Bonus 2, admittance.** Measures f_ext, outer model Md p̈̃ + Dd p̃̇ + Kd p̃ = f (p̃ = pc − pd) produces pc, stiff inner
workspace loop tracks pc. Steady state p̃ = Kd⁻¹ f = −20 mm in Scenario A. Rendered stiffness limited by the inner loop's bandwidth, needs a force sensor.

**Bonus 3, impedance.** No force measurement. F = M̃ẍd + C̃ẋd + Ñ + Dė + Ke →
**M̃ë + (C̃ + D)ė + Ke = −F_ext** (spring K + damper D on the robot's own inertia M̃).
Lyapunov (f = 0, constant xd): V = ½ėᵀM̃ė + ½eᵀKe, V̇ = −ėᵀDė + ½ėᵀ(M̃̇ − 2C̃)ė = −ėᵀDė; M̃̇ − 2C̃ is skew
(J⁻ᵀ(Ṁ − 2C)J⁻¹ + A − Aᵀ, A = M̃J⁻¹J̇J⁻¹). LaSalle → x = xd. Note C̃ẋ**d** (not C̃ẋ) is what makes the skew step work.
Predictions: Scenario A p̃ = K⁻¹f = −20 mm; Scenario B springs in series δ = K d/(K + ke) = 1.82 mm, f = 1.82 N.
D = 20 at Ts = 0.01 unstable: held damper needs λmax(M̃⁻¹D)·Ts < 2; M̃(qd) smallest eigenvalue 1.6e-4 → λmax = 863 s⁻¹ → 8.6 (unstable), 0.86 at Ts = 0.001 (stable).

---

## 5. Results questions — numbers to quote

| Topic | Number |
|---|---|
| Sim Task 1 (ζ = 1, ω_n = 5) | settles 1.0–1.9 s, joint 3 OS 7.6 % (sampling + small inertia of joints 3–4), error < 2.2e-4 rad after 3 s |
| Sim Task 2 on M = 2M̂ | robust: no overshoot, ts 0.82–0.94 s; CTC on same plant: 4–14 % OS, RMSE 19–21 % higher |
| Robot Task 1 | at rest 1.03 s, joints 1–2 within one encoder count (1.5 mrad), joints 3–4 ≈ 7 mrad short, τmax 1.09 N·m, 100 Hz |
| Robot Task 2 | ‖z(0)‖ = 0.0044 < ε = 0.0075 (never chatters), joint 3 2.4 mrad, joint 4 4.3 mrad |
| CTC vs robust on robot | almost the same; robust slightly better on joint 3 because the in-layer term adds stiffness (ΔKp up to +27) |
| Why sim ≠ robot | friction (Coulomb), velocity delay of the sampled loop, retuned gains; sim uses Kp = 25I, Kd = 10I |
| Bonus 3 sim | A: −20.01 mm vs −20.0 predicted, OS 42 %; B: 1.81 N vs 1.82 N; RMSE 0.23 mm (6.3 mm without friction comp.) |
| Bonus 3 robot | stiffness 99.0 / 100.8 / 101.9 N/m vs K = 100; prediction error 0.5–0.6 mm RMS; spec formula without τ_c overestimates by 7.7 mm in z (Coulomb 0.77 N) |

**Likely "why" questions**
- *Joint 3 overshoots 55 % on the robot though ζ3 = 1.3?* The design ζ ignores the half viscous term
  (reduces effective damping) and the Coulomb term, which pushes with full F̂c until e changes sign; plus the delayed velocity in the sampled loop.
- *Why is joint 3 not exactly at zero?* PD + static friction dead band (eq. 31); no integral by design.
- *Why ±1.5 N·m saturation?* Safety on the hardware; the largest commanded torque is 1.2 N·m, so it never saturates.
- *Is impedance really torque control on the robot?* Motors in current mode, Δτ = JᵀKΔe + Coulomb switch;
  stiffness follows K (K = 50 run gave 52 N/m).
