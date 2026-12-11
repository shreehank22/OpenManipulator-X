%% Bonus Task 1: workspace computed torque simulation
clear; clc; close all;

%% Load robot parameters
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root, 'generated_dynamics'));
R = load(fullfile(root, 'Identification', 'identification_result.mat'));
identified = R.x_opt_vec(:);
p = [R.p(1:6); identified(1:16); R.id_info.g];
pf = identified(17:20);

%% Simulation and controller settings
Ts = 0.01;
t = 0:Ts:10;
N = length(t);
omega = 2*pi/5;

omega_n = 5;    % Natural frequency (rad/s)
zeta = 1;       % Damping ratio

Kp = omega_n^2 * eye(4);
Kd = 2*zeta*omega_n * eye(4);

q = zeros(4,N);
dq = zeros(4,N);
x = zeros(4,N);
xd = zeros(4,N);
tau = zeros(4,N);
detJ = zeros(1,N);
q(:,1) = [0; 0; 0; pi/4];

%% Simulate the robot
for k = 1:N
    % Desired circle and its first two derivatives
    xd(:,k) = [0.20 + 0.05*cos(omega*t(k));
               0.05*sin(omega*t(k)); 0.10; pi/4];
    dxd = [-0.05*omega*sin(omega*t(k));
            0.05*omega*cos(omega*t(k)); 0; 0];
    ddxd = [-0.05*omega^2*cos(omega*t(k));
            -0.05*omega^2*sin(omega*t(k)); 0; 0];

    [tau(:,k), x(:,k), J] = workspace_controller( ...
        q(:,k), dq(:,k), xd(:,k), dxd, ddxd, p, pf, Kp, Kd);
    detJ(k) = det(J);
    if k == N
        break;
    end

    % Hold the torque constant for one sample and integrate using RK4.
    dynamics = @(state) [state(5:8); M_fun(state(1:4),p) \ ( ...
        tau(:,k) - C_fun(state(1:4),state(5:8),p)*state(5:8) ...
        - G_fun(state(1:4),p) - ViscousFriction_fun(state(5:8),pf))];
    state = [q(:,k); dq(:,k)];
    k1 = dynamics(state);
    k2 = dynamics(state + Ts*k1/2);
    k3 = dynamics(state + Ts*k2/2);
    k4 = dynamics(state + Ts*k3);
    state = state + Ts*(k1 + 2*k2 + 2*k3 + k4)/6;
    q(:,k+1) = state(1:4);
    dq(:,k+1) = state(5:8);
end

%% Tracking results
error_history = xd - x;
second_revolution = t >= 5;
position_error = error_history(1:3,second_revolution);
rmse = sqrt(mean(sum(position_error.^2,1)));
fprintf('Position RMSE from 5 to 10 s: %.8g m\n', rmse);
fprintf('Minimum absolute Jacobian determinant: %.8g\n', min(abs(detJ)));

%% Plots
figure('Name','Workspace coordinates');
for i = 1:4
    subplot(4,1,i);
    plot(t,x(i,:),t,xd(i,:),'--');
    ylabel(sprintf('x_%d',i)); grid on;
    if i == 1, legend('Actual','Desired'); end
end
xlabel('Time (s)');

figure('Name','End effector path');
plot(x(1,:),x(2,:),xd(1,:),xd(2,:),'--');
axis equal; grid on; xlabel('x (m)'); ylabel('y (m)');
legend('Actual','Desired');

figure('Name','Workspace error');
plot(t,error_history.'); grid on; xlabel('Time (s)');
ylabel('Error (m or rad)'); legend('x','y','z','pitch');

figure('Name','Joint positions');
plot(t,q.'); grid on; xlabel('Time (s)'); ylabel('Joint angle (rad)');
legend('Joint 1','Joint 2','Joint 3','Joint 4');

figure('Name','Control torques');
plot(t,tau.'); grid on; xlabel('Time (s)'); ylabel('Torque (N m)');
legend('Joint 1','Joint 2','Joint 3','Joint 4');

figure('Name','Jacobian determinant');
plot(t,detJ); grid on; xlabel('Time (s)'); ylabel('det J_a');