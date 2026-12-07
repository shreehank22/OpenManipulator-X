function [tau, e, e_dot] = inverse_controller(q, q_dot, q_d, q_dot_d, q_ddot_d, Kp, Kv, p, pf)
%INVERSE_CONTROLLER Joint-space inverse dynamics (computed torque) controller
%
%   [tau, e, e_dot] = inverse_controller(q, q_dot, q_d, q_dot_d, q_ddot_d, Kp, Kv, p, pf)
%
%   tau = M(q)*(q_ddot_d + Kv*e_dot + Kp*e) + C(q,q_dot)*q_dot + G(q) + Fv*q_dot
%   with e = q_d - q and e_dot = q_dot_d - q_dot.
%
%   Inputs (SI units: rad, rad/s, rad/s^2):
%     q, q_dot            4x1 measured joint positions and velocities
%     q_d, q_dot_d,
%     q_ddot_d            4x1 desired position, velocity, acceleration
%     Kp, Kv              4x4 proportional and derivative gain matrices
%     p                   23x1 dynamic parameters (see README)
%     pf                  4x1 viscous friction parameters
%   Outputs:
%     tau                 4x1 joint torques [N m]
%     e, e_dot            4x1 position and velocity errors (for logging)
%
%   Used unchanged in simulation (problem_1.m) and on the robot (problem_1_robot.m).

% Tracking errors
e     = q_d     - q;
e_dot = q_dot_d - q_dot;

% Model terms at the current state
M  = M_fun(q, p);
C  = C_fun(q, q_dot, p);
G  = G_fun(q, p);
Fv = ViscousFriction_fun(q_dot, pf);

% Computed torque law
tau = M*q_ddot_d + C*q_dot + G + M*(Kv*e_dot + Kp*e) + Fv;
end