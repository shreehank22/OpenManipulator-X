# Model-Based Control of the OpenManipulator-X

MATLAB control of the 4-DOF ROBOTIS OpenManipulator-X, from dynamic model identification to
joint-space, workspace, admittance and impedance control. Every controller is checked in
simulation and then run on the real arm in current (torque) mode at 100 Hz through the DYNAMIXEL SDK.

Course work for RBE 502 Robot Control. The full write-up is in
[OpenManipX-Project2/report/skate_project2.pdf](OpenManipX-Project2/report/skate_project2.pdf).

## Highlights

| Area | Result |
|---|---|
| System identification | Model explains about 80 % of the torque variance on the gravity-loaded joints 2 and 3 (R² = 0.80, 0.81) |
| Computed torque control (robot) | All joints at rest within about 1 s with no torque saturation. Joints 1–2 end within 0.3 mrad (below one encoder count), joints 3–4 within 7.3 mrad |
| Robust control (simulation, 2× inertia error) | Overshoot of computed torque control (4–14 %) removed, settling about 2× faster, RMSE 19–21 % lower on every joint |
| Workspace control (Bonus 1) | Circle of radius 5 cm tracked with 0.86 mm RMSE in simulation and 12.6 mm on the robot |
| Admittance control (Bonus 2, simulation) | 2 N push gives a 20.006 mm deviation (20 mm predicted). Wall penetration is 1.77 mm (1.82 mm predicted) |
| Impedance control (Bonus 3, robot) | Measured stiffness 99.0 / 100.8 / 101.9 N/m along x / y / z against a 100 N/m target |
| Differential kinematics (Project 1) | Final position error 0.75 mm. Null-space optimization raises manipulability by 10.5 % |

## Repository layout

```
OpenManipulator-X/
├── OpenManipX-Phase1/       Project 1 simulation: differential-kinematics position control
│                            and manipulability optimization in the null space
├── OpenManipX-Phase2/       Project 1 on the robot, compared with simulation (see its README)
├── OpenManipX-Project2/     Project 2: dynamics-based control
│   ├── skate_project2/code/ controllers, simulator, robot scripts, plotting
│   ├── skate_project2/data/ logged simulation and robot runs (.mat, .log)
│   ├── report/              LaTeX report, PDF and figures
│   └── demo_prep.md         hardware checklist for the live demo
├── Identification/          parameter estimation and model validation
├── generated_dynamics/      generated M_fun, C_fun, G_fun, FK_fun, ViscousFriction_fun
├── Communication_Code/      DYNAMIXEL interface (Robot.m)
└── *.m                      setup, dynamics generation, excitation and example scripts
```

### Project 2 code (`OpenManipX-Project2/skate_project2/code`)

| Part | Simulation | Robot | Controller |
|---|---|---|---|
| Task 1: computed torque control | `problem_1.m` | `problem_1_robot.m` | `inverse_controller.m` |
| Task 2: robust control | `problem_2.m` | `problem_2_robot.m` | `robust_controller.m` |
| Bonus 1: workspace control | `bonus_1.m` | `bonus_1_robot.m` | `workspace_controller.m` |
| Bonus 2: admittance control | `bonus_2.m` | `bonus_2_robot.m` | `admittance_controller.m` |
| Bonus 3: impedance control | `bonus_3.m` | `bonus_3_robot.m` | `impedance_controller.m` |

Shared pieces: `load_model.m` loads the identified parameters, `rk4_step.m` is the simulator
integrator, `analytic_jacobian.m` and `analytic_jacobian_dot.m` give the task-space kinematics,
`stop_robot.m` shuts the arm down safely, and the `plot_*.m` scripts build the report figures,
including robot runs overlaid on simulations with the same gains (`plot_sim_vs_robot.m`).

## Approach

1. **Identification.** A multi-harmonic trajectory excites every joint. The signals are filtered
   with a zero-phase Butterworth filter, and the inertial and viscous-friction parameters are
   estimated by bound-constrained least squares (CasADi / IPOPT).
2. **Joint-space control.** Computed torque control with gains set from the damping ratio and
   natural frequency of each joint, and a robust controller with an extra term that makes it
   tolerate model error.
3. **Hardware.** Commanded torques are converted to motor currents and saturated at ±1.5 N m.
   A run stops near a joint limit, on a large error or on an invalid reading. Three changes made
   the robot match the design:
   - USB latency timer set to 1 ms, which brought the loop from about 20 Hz to 100 Hz
   - Coulomb friction compensation with its direction taken from the error, which removed
     stalls of up to 0.27 rad
   - Velocity estimated from position differences, which removed a 50 ms lag in the servo
     velocity reading
4. **Task-space control.** Workspace computed torque control on the analytic Jacobian of
   position and pitch, whose determinant gives every singular configuration in closed form.
   Admittance and impedance controllers are built on top of it, with the external force
   estimated from the motor currents, since the arm has no force sensor.

## Setup

### MATLAB and the DYNAMIXEL SDK
1. Install MATLAB on Linux.
2. Download the [DYNAMIXEL SDK](https://emanual.robotis.com/docs/en/software/dynamixel/dynamixel_sdk/download/#repository)
   and build the native library:
   ```bash
   cd <your_dynamixel_sdk>/c/build/linux64
   make clean && make
   ```
3. Set the SDK paths in [init_libraries.m](init_libraries.m), or follow the
   [MATLAB Linux setup guide](https://emanual.robotis.com/docs/en/software/dynamixel/dynamixel_sdk/library_setup/matlab_linux/#matlab-linux).
4. Give access to the serial port and set its latency timer to 1 ms. The timer goes back to 16 ms
   every time the adapter is plugged in again, and at 16 ms the loop runs too slowly for these gains:
   ```bash
   ls /dev/ttyUSB*
   sudo chmod a+rw /dev/ttyUSB0
   echo 1 | sudo tee /sys/bus/usb-serial/devices/ttyUSB0/latency_timer
   ```

### Identification (optional)
CasADi is needed by
[Identification/estimate_system_parameters_casadi.m](Identification/estimate_system_parameters_casadi.m).
Set the local CasADi path inside that script.

## Running

### Project 2 controllers
From MATLAB, `cd OpenManipX-Project2/skate_project2/code`. The scripts add their own paths.
- Run the simulation script of a part first (for example `problem_1`), then its `_robot` script.
- Robot scripts log every run to `skate_project2/data` and print the RMSE and final errors.

### Identification workflow
1. Generate the dynamics: [dynamics_manipulator_complete.m](dynamics_manipulator_complete.m)
2. Collect excitation data on the robot: [system_ID.m](system_ID.m)
3. Filter and estimate: [Identification/Identification_filtered_v2.m](Identification/Identification_filtered_v2.m)
4. Validate the reconstructed torques: [Identification/validate_identified_model.m](Identification/validate_identified_model.m)

### Basic hardware examples
- Position control: [example_joint_control.m](example_joint_control.m)
- Current control: [example_current_control.m](example_current_control.m)

## Safety
- `system_ID.m` commands multi-harmonic trajectories. Check the clearance around the arm first.
- Current mode gives no position holding: support the arm when switching modes and at shutdown,
  and keep the power cutoff within reach.
- Start with conservative gains, and run every gain set in simulation before the robot.

## Model conventions

```text
M(q) q̈ + C(q, q̇) q̇ + G(q) + Fv q̇ = τ          (q in rad, q̇ in rad/s, τ in N m)
```

Parameter vector used by `M_fun`, `C_fun`, `G_fun`, `FK_fun`:
```text
p  = [a0 d1 a1 d2 a2 ell_e m1 m2 m3 m4
      Ixx1 Iyy1 Izz1 Ixx2 Iyy2 Izz2 Ixx3 Iyy3 Izz3 Ixx4 Iyy4 Izz4 g]'
pf = [fv1 fv2 fv3 fv4]'      viscous friction
```

Building `p` and `pf` from the identification result (Project 2 does this in `load_model.m`):
```matlab
R = load('identification_result.mat');
a = R.x_opt_vec(:);
p  = [R.p(1:6); a(1:16); R.id_info.g];
pf = a(17:20);
M = M_fun(q, p);  C = C_fun(q, qdot, p);  G = G_fun(q, p);
```

`current_to_torque` and `torque_to_current` are approximate linear maps (I ≈ 0.57 τ), based on the
[XM430-W350 datasheet](https://emanual.robotis.com/docs/en/dxl/x/xm430-w350/).
