%% Bonus Task 1: workspace control on the real robot

clear; clc;
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root,'Communication_Code'), fullfile(root,'generated_dynamics'));

Ts = 0.01; tf = 10; 

omega_n = 15;    % Natural frequency (rad/s)
zeta = 0.7;       % Damping ratio

Kp = omega_n^2 * eye(4);
Kd = 2*zeta*omega_n * eye(4);

% Error-directed friction assistance adapted from the joint-space reference.
% J\(xd-x) is a local approximation, not an exact joint-position error.
use_friction_compensation = true;
Fc = [0.01; 0.17; 0.13; 0.08]; % reference estimates, N m
friction_scale = 0.6; % Existing scale; validate in simulation before hardware use.
error_width = 0.01; % rad, smoothing width for local joint error

q_start = [0; 0; 0; pi/4];
start_tolerance = 0.10; % rad per joint
% Joint bounds and current cap copied from problem_1_robot2.m.
margin = deg2rad(10);
q_min = [-1.5; -1.5; -1.5; -1.7] + margin;
q_max = [ 1.5;  1.5;  1.4;  1.97] - margin;
tau_max = 1.5; % N m
current_limit_mA = 1000*torque_to_current(tau_max)*ones(4,1);
R = load(fullfile(root,'Identification','identification_result.mat'));
a = R.x_opt_vec(:);
p = [R.p(1:6); a(1:16); R.id_info.g];
pf = zeros(4,1); % Reference disables modeled viscous compensation on hardware.
data_dir = fullfile(root,'data');
if ~exist(data_dir,'dir'), mkdir(data_dir); end
log_file = fullfile(data_dir,['bonus_1_new_' datestr(now,'yyyymmdd_HHMMSS_FFF') '.mat']);

% Check the complete path and support the arm while changing modes.
init_libraries;
robot = Robot();
readings = robot.getJointsReadings();
if any(~isfinite(readings(:)))
    error('Invalid initial joint readings.');
end
fprintf('Current joint positions (rad): %s\n',mat2str(deg2rad(readings(1,:)),4));
fprintf('Moving to starting pose. Support the arm during the mode switch.\n');
robot.writeMode('p');
robot.writeTime(3);
robot.writeJoints(rad2deg(q_start).');
pause(4);
readings = robot.getJointsReadings();
q0 = deg2rad(readings(1,:).');
fprintf('Position after move (rad): %s\n',mat2str(q0.',4));
if any(~isfinite(readings(:))) || any(q0 <= q_min | q0 >= q_max) || ...
        any(abs(q0-q_start) > start_tolerance)
    error('Starting pose was not reached or joint readings are invalid.');
end
fprintf('Support the arm during the next mode switch and at shutdown.\n');
input('With clearance checked and emergency cutoff ready, press Enter to start: ','s');
% Recheck after waiting, before switching to current control.
readings = robot.getJointsReadings();
q0 = deg2rad(readings(1,:).');
if any(~isfinite(readings(:))) || any(q0 <= q_min | q0 >= q_max) || ...
        any(abs(q0-q_start) > start_tolerance)
    error('Initial joint readings are invalid, outside bounds, or too far from the start.');
end
fprintf('Initial joint positions (rad): %s\n',mat2str(q0.',4));

%% Control and log at every sample
N = ceil(tf/Ts)+2;
time = nan(1,N); dt = nan(1,N);
q = nan(4,N); dq = nan(4,N); x = nan(4,N); xd = nan(4,N);
current_measured_mA = nan(4,N); current_commanded_mA = nan(4,N);
tau_requested = nan(4,N); tau_commanded = nan(4,N); tau_friction = nan(4,N);
detJ = nan(1,N); jacobian_rcond = nan(1,N);
n = 0; stop_reason = 'completed'; mode_attempted = false;
try
    mode_attempted = true;
    robot.writeMode('c'); % Torque is disabled and re-enabled during this call.
    run_clock = tic;
    previous_time = NaN;
    while toc(run_clock) < tf && n < N
        sample_clock = tic;
        readings = robot.getJointsReadings();
        now_time = toc(run_clock);
        qi = deg2rad(readings(1,:).');
        dqi = deg2rad(readings(2,:).');
        if any(~isfinite(readings(:))) || any(qi <= q_min | qi >= q_max)
            stop_reason = 'invalid reading or joint boundary';
            break;
        end
        if now_time >= tf, break; end
        omega = 2*pi/5;
        desired = [0.20+0.05*cos(omega*now_time); 0.05*sin(omega*now_time); 0.10; pi/4];
        desired_dot = [-0.05*omega*sin(omega*now_time); 0.05*omega*cos(omega*now_time); 0; 0];
        desired_ddot = [-0.05*omega^2*cos(omega*now_time); -0.05*omega^2*sin(omega*now_time); 0; 0];
        [requested, actual, J] = workspace_controller(qi,dqi,desired,desired_dot,desired_ddot,p,pf,Kp,Kd);
        condition = rcond(J);
        % Map workspace error to a local joint-error direction.
        friction_torque = zeros(4,1);
        if use_friction_compensation
            local_joint_error = J \ (desired - actual);
            friction_torque = friction_scale*Fc.*tanh(local_joint_error/error_width);
        end
        requested = requested + friction_torque;
        current = 1000*torque_to_current(requested);
        if any(~isfinite(current))
            stop_reason = 'nonfinite control command';
            break;
        end
        current = max(-current_limit_mA,min(current_limit_mA,current));
        n = n+1;
        time(n) = now_time;
        if n > 1, dt(n) = now_time-previous_time; end
        previous_time = now_time;
        q(:,n) = qi; dq(:,n) = dqi; x(:,n) = actual; xd(:,n) = desired;
        current_measured_mA(:,n) = readings(3,:).';
        current_commanded_mA(:,n) = current;
        tau_requested(:,n) = requested;
        tau_friction(:,n) = friction_torque;
        tau_commanded(:,n) = current_to_torque(current/1000);
        detJ(n) = det(J); jacobian_rcond(n) = condition;
        robot.writeCurrents(current.');
        while toc(sample_clock) < Ts
        end
    end
catch err
    stop_reason = ['error: ' err.message];
end
% Zero current does not support the arm against gravity.
if mode_attempted
    try
        robot.writeCurrents(zeros(1,4));
    catch err
        stop_reason = [stop_reason '; zero-current command failed: ' err.message];
        warning('Zero-current command failed; use emergency cutoff if necessary.');
    end
end

time=time(1:n); dt=dt(1:n); q=q(:,1:n); dq=dq(:,1:n); x=x(:,1:n); xd=xd(:,1:n);
current_measured_mA=current_measured_mA(:,1:n); current_commanded_mA=current_commanded_mA(:,1:n);
tau_requested=tau_requested(:,1:n); tau_commanded=tau_commanded(:,1:n);
tau_friction=tau_friction(:,1:n);
detJ=detJ(1:n); jacobian_rcond=jacobian_rcond(1:n);
tau_measured=current_to_torque(current_measured_mA/1000);
save(log_file,'time','dt','q','dq','x','xd','q0','q_start','tau_requested', ...
    'tau_commanded','tau_measured','current_measured_mA','current_commanded_mA', ...
    'detJ','jacobian_rcond','Ts','tf','Kp','Kd','p','pf','q_min','q_max', ...
    'current_limit_mA','margin','tau_max','stop_reason','tau_friction', ...
    'use_friction_compensation','Fc','friction_scale','error_width');
fprintf('Stopped: %s\nSaved %d samples to %s\n',stop_reason,n,log_file);
if n == 0, return; end
second = time >= 5;
if any(second) && time(end) >= 9.9
    error_position = xd(1:3,second)-x(1:3,second);
    fprintf('Position RMSE over second revolution: %.6g m\n',sqrt(mean(sum(error_position.^2,1))));
else
    fprintf('Full second revolution was not recorded.\n');
end
fprintf('For the required comparison, plot this log together with a simulation using the same gains.\n');

%% Hardware plots
error_history = xd-x;
figure('Name','Workspace coordinates');
for i=1:4
    subplot(4,1,i); plot(time,x(i,:),time,xd(i,:),'--'); grid on;
    ylabel(sprintf('x_%d',i));
    if i==1, legend('Measured','Desired'); end
end
xlabel('Time (s)');
figure('Name','End effector path');
plot(x(1,:),x(2,:),xd(1,:),xd(2,:),'--'); axis equal; grid on;
xlabel('x (m)'); ylabel('y (m)'); legend('Measured','Desired');
figure('Name','Workspace tracking errors');
plot(time,error_history.'); grid on; xlabel('Time (s)'); ylabel('Error (m or rad)');
legend('x','y','z','pitch');
figure('Name','Joint positions');
plot(time,q.'); grid on; xlabel('Time (s)'); ylabel('Joint angle (rad)');
legend('Joint 1','Joint 2','Joint 3','Joint 4');
figure('Name','Joint torques');
for i=1:4
    subplot(4,1,i); plot(time,tau_commanded(i,:),time,tau_measured(i,:),'--'); grid on;
    ylabel(sprintf('tau_%d (N m)',i));
    if i==1, legend('Commanded','Estimated from current'); end
end
xlabel('Time (s)');
figure('Name','Jacobian determinant');
plot(time,detJ); grid on; xlabel('Time (s)'); ylabel('det J_a');
