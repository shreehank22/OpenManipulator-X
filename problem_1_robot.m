%% OpenManipulator-X forward dynamics simulation
clc, clear all, close all;

%% Paths
addpath("Communication_Code");
addpath("generated_dynamics");
init_libraries;

%% Define Robot & Write mode
robot = Robot();
robot.writeMode('c');

%% Timing
t_sample = 0.01;
tfin = 10;
t = 0:t_sample:tfin;
N = length(t);

%% Factor from degres to rad
factor_degre_to_rad = pi/180;
factor_mA_to_A = 1/1000;
factor_A_to_mA = 1000/1;


%% State variables
q_real = zeros(4, length(t)+1);
q_dot_real = zeros(4, N+1);
current_real = zeros(4, length(t)+1);
tau_k = zeros(4, N);
tau_k_clipped = zeros(4,N);
dt = zeros(1, N);
e     = zeros(4, N);
e_dot = zeros(4, N);

%% Read Initial Conditions
joint_readings = robot.getJointsReadings();
q_real(:, 1) = joint_readings(1, :)*factor_degre_to_rad;
q_dot_real(:, 1) = joint_readings(2, :)*factor_degre_to_rad;
current_real(:, 1) = joint_readings(3, :)*factor_mA_to_A;

%% Desired states for each joint
q_d = [0.5;-0.35;0.30;0.15];
q_dot_d  = zeros(4,1);
q_ddot_d = zeros(4,1);

%% System parameters
R =load('Identification/identification_result.mat');
p = [R.p(1:6); ...
     R.x_opt_vec(1); R.x_opt_vec(2); R.x_opt_vec(3); R.x_opt_vec(4); ...
     R.x_opt_vec(5); R.x_opt_vec(6); R.x_opt_vec(7); ...
     R.x_opt_vec(8); R.x_opt_vec(9); R.x_opt_vec(10); ...
     R.x_opt_vec(11); R.x_opt_vec(12); R.x_opt_vec(13); ...
     R.x_opt_vec(14); R.x_opt_vec(15); R.x_opt_vec(16); ...
     R.id_info.g];
pf = [R.x_opt_vec(17); R.x_opt_vec(18); R.x_opt_vec(19); R.x_opt_vec(20)];

%% Control Gains
zeta = 1;
wn = 5;
Kp = wn^2 * eye(4);
Kv = 2*wn*zeta*eye(4);
%% Main simulation loop
for k = 1:N
    tic
    % Computed torque control (inverse_controller.m)
    [tau_k(:,k), e(:,k), e_dot(:,k)] = inverse_controller( ...
        q_real(:,k), q_dot_real(:,k), q_d, q_dot_d, q_ddot_d, Kp, Kv, p, pf);

    % Clipping torque of each joint based on max|τ|	0.111	1.244	0.489	0.135
    tauMax = [0.111; 1.244; 0.489; 0.135];
    tau_k_clipped(:,k) = min(max(tau_k(:,k), -tauMax), tauMax);
    tau_k(:,k) = tau_k_clipped(:,k);

    % Current to torque mapping
    current = torque_to_current(tau_k(:,k));

    % This is the mapping to mA
    current_mA = current*factor_A_to_mA;
    
    robot.writeCurrents(current_mA);
    while toc<t_sample
    end
    % RK4 integration on x = [q; q_dot]
    dt(k) = toc;
    % h = t_sample;
    xk = [q_real(:,k); q_dot_real(:,k)];
    
    % % This model is just an approximation of the system.
    % % Feel free to modify the model based on the system
    % f = @(x) [ ...
    %     x(5:8); ...
    %     M_fun(x(1:4), p) \ (tau_k(:,k) ...
    %     - C_fun(x(1:4), x(5:8), p) * x(5:8) ...
    %     - G_fun(x(1:4), p) ...
    %     - ViscousFriction_fun(x(5:8), pf)) ...
    % ];
    % % Runge Kutta
    % k1 = f(xk);
    % k2 = f(xk + 0.5*h*k1);
    % k3 = f(xk + 0.5*h*k2);
    % k4 = f(xk + h*k3);
    % 
    % x_next = xk + (h/6) * (k1 + 2*k2 + 2*k3 + k4);
    % % Update the states of the system
    % q_(:,k+1) = x_next(1:4);
    % q_dot(:,k+1) = x_next(5:8);

    % Update measurements
    joint_readings = robot.getJointsReadings();
    q_real(:, k+1) = joint_readings(1, :)*factor_degre_to_rad;
    q_dot_real(:, k+1) = joint_readings(2, :)*factor_degre_to_rad;
    current_real(:, k+1) = joint_readings(3, :)*factor_mA_to_A;

end

%% Plots
media_dir = fullfile("Project2", "Media");   % figures are saved here as .png and .pdf
fig_tag   = "Q1";

% Joint positions
fig_pos = figure;
for i = 1:4
    subplot(2,2,i);
    plot(t, q(i,1:N), LineWidth=1.5); hold on;
    yline(q_d(i), "--r", LineWidth=1.2); hold off;
    xlabel("Time (s)"); ylabel(sprintf("q_%d (rad)", i));
    title(sprintf("Joint %d position", i)); grid on;
    legend("q", "q_d", "Location", "best");
end
sgtitle("Computed torque control: joint positions");

% (Draft kept for reference: all velocities on one axis.
%  Bug if re-enabled: `for i = i:4` should be `for i = 1:4`.)
% figure;
% for i = i:4
%     plot(t, q_dot(i,1:N), LineWidth=1.5); hold on;
%     xlabel("Time (s)"); ylabel(sprintf("q_dot%d (rad/s)", i));
%     title(sprintf("Joint Velocities")); grid on;
%     legend("q", "q_d", "Location", "best");
% end

% Joint velocities
fig_vel = figure;
for i = 1:4
    subplot(2,2,i);
    plot(t, q_dot(i,1:N), LineWidth=1.5); hold on;
    yline(q_dot_d(i), "--r", LineWidth=1.2); hold off;
    xlabel("Time (s)"); ylabel(sprintf("$\\dot{q}_%d$ (rad/s)", i), Interpreter="latex");
    title(sprintf("Joint %d velocity", i)); grid on;
    legend("$\dot{q}$", "$\dot{q}_d$", "Location", "best", Interpreter="latex");
end
sgtitle("Computed torque control: joint velocities");

% Tracking errors
fig_err = figure;
for i = 1:4
    subplot(2,2,i);
    plot(t, e(i,:), LineWidth=1.5); hold on;
    yline(0, "--k", LineWidth=1.0); hold off;
    xlabel("Time (s)"); ylabel(sprintf("e_%d (rad)", i));
    title(sprintf("Joint %d tracking error", i)); grid on;
end
sgtitle("Computed torque control: tracking errors e = q_d - q");

% Control torques
fig_tau = figure;
for i = 1:4
    subplot(2,2,i);
    plot(t, tau_k(i,:), LineWidth=1.5);
    xlabel("Time (s)"); ylabel(sprintf("\\tau_%d (N m)", i));
    title(sprintf("Joint %d control torque", i)); grid on;
end
sgtitle("Computed torque control: control torques");

% % Save figures to Project2/Media as "<name> vs time Q1.png" and ".pdf"
% save_figure(fig_pos, "Joint position vs time " + fig_tag, media_dir);
% save_figure(fig_vel, "Joint Velocity vs time " + fig_tag, media_dir);
% save_figure(fig_err, "Tracking error vs time " + fig_tag, media_dir);
% save_figure(fig_tau, "Control torque vs time " + fig_tag, media_dir);

%% Animation
% 3D animation of the simulated motion (replayed after the simulation)
% Uses the URDF model, as in DifferentialInverseKinematicsController.m.
% The URDF joint zeros and signs match FK_fun, so q is used directly.
% Created with the help of Claude
robot = createRigidBodyTree;
robot.DataFormat = "column";
qFull = homeConfiguration(robot);   % 4 arm joints + 2 gripper joints
qFull(:) = 0;
armJointIdx = 1:4;

% End-effector path and target, from the same kinematics as the dynamics model
x_ee   = FK_fun(q(:,1:N), p);       % 3 x N
x_goal = FK_fun(q_d, p);

frame_skip = 5;                     % draw every 5th sample (0.05 s)
figure('Name', 'Computed torque control: animation');
for k = 1:frame_skip:N
    t_frame = tic;
    qFull(armJointIdx) = q(:,k);
    show(robot, qFull, "PreservePlot", false, "Frames", "off");
    hold on;
    plot3(x_goal(1), x_goal(2), x_goal(3), "ro", "MarkerSize", 8, "LineWidth", 2);
    plot3(x_ee(1,1:k), x_ee(2,1:k), x_ee(3,1:k), "b-", "LineWidth", 1.5);
    hold off;
    axis([-0.1 0.4 -0.3 0.3 0 0.4]);
    grid on;
    title(sprintf("t = %.2f s", t(k)));
    drawnow;
    while toc(t_frame) < frame_skip*t_sample   % play back at about real time
    end
end