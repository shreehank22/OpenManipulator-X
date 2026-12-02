clear;clc;close all;

codeDir = fileparts(mfilename('fullpath'));
addpath(fullfile(codeDir,'generated_dynamics'));

% model parameters (nominal model, used by the controllers)

[p,pf] = load_model();

% true plant: inertia differs from the nominal M_hat = M_fun(q,p)
% M_true = (1+delta)*M_hat, C, G, Fv unchanged  ->  alpha = delta/(1+delta)

delta = 1;
alpha = delta/(1+delta);

plant_params.p = p;
plant_params.pf = pf;
plant_params.M = @(q) (1+delta)*M_fun(q,p);
plant_params.fext = [];

% initial conditions

q_0 = [0.1;0.1;0.1;0];
qdot_0 = [0;0;0;0];

% desired position, velocity and acceleration

qdot_d = [0;0;0;0];
q_d = [0.50;-0.35;0.30;0.15];
qddot_d = [0;0;0;0];

% gains (same as Task 1)

Kp = diag([25;25;25;25]);
Kd = diag([10;10;10;10]);

% robust term

rho = 16.3;          % Lyapunov bound alpha/(1-alpha)*||Kp*e0|| [rad/s^2]
epsilon = 8.7e-4;    % Jury no-ringing: eps >= rho*q3*Ts/(1-kd*Ts), +20%

% Lyapunov matrix: H'*Q + Q*H = -P (kron form, no Control System Toolbox)

H = [zeros(4) eye(4); -Kp -Kd];
P = blkdiag(eye(4),0.04*eye(4));
Q = reshape(-(kron(eye(8),H') + kron(H',eye(8))) \ P(:),8,8);

tau_max = 5;

T_s = 0.01; % sampling time
T_f = 10;
N = round(T_f/T_s)+1;

% problem 2 loop: robust controller and computed torque baseline on the same plant

ctrl_names = ["robust","CTC"];
for c = 1:2
    t = zeros(N,1);
    q = zeros(4,N+1);
    qdot = zeros(4,N+1);
    e = zeros(4,N);
    tau = zeros(4,N);
    w = zeros(4,N);
    z = zeros(4,N);

    x = [q_0;qdot_0];
    q(:,1) = q_0;
    qdot(:,1) = qdot_0;

    for k = 1:N
        t(k) = (k-1)*T_s;
        e(:,k) = q_d - x(1:4);
        if ctrl_names(c) == "robust"
            [tau_k,w(:,k),z(:,k)] = robust_controller(x(1:4),x(5:8),q_d,qdot_d,qddot_d,Kp,Kd,Q,rho,epsilon,p,pf);
        else
            tau_k = inverse_controller(x(1:4),x(5:8),q_d,qdot_d,qddot_d,Kp,Kd,p,pf);
        end
        tau(:,k) = saturation(tau_k,-tau_max,tau_max);
        x_next = rk4_step(x,tau(:,k),T_s,t(k),plant_params);
        x = x_next;
        q(:,k+1) = x(1:4);
        qdot(:,k+1) = x(5:8);
    end

    res.(ctrl_names(c)) = struct('t',t,'q',q,'qdot',qdot,'e',e,'tau',tau,'w',w,'z',z);
end

R = res.robust;
B = res.CTC;

% plotting: robust (solid) vs computed torque baseline (dashed)

q_ref = repmat(q_d,1,N);
tag = "d" + delta + "_rho" + rho + "_eps" + epsilon + "_p2" + P(5,5);

f1 = plot_joints(R.t,R.q(:,1:N),{B.q(:,1:N),q_ref},[],'$q$ [rad]','Task 2: joint positions',{'robust','CTC','$q_d$'});
f2 = plot_joints(R.t,R.qdot(:,1:N),B.qdot(:,1:N),[],'$\dot{q}$ [rad/s]','Task 2: joint velocities',{'robust','CTC'});
f3 = plot_joints(R.t,R.e,B.e,[],'$e$ [rad]','Task 2: tracking error',{'robust','CTC'});
f4 = plot_joints(R.t,R.tau,B.tau,[],'$\tau$ [N m]','Task 2: control torques',{'robust','CTC'});

% ||z|| with the boundary layer width

zn = vecnorm(R.z);
f5 = figure('Name','Task 2: sliding variable','Units','inches','Position',[1 1 7 3]);
theme(f5,'light');
semilogy(R.t,zn,'LineWidth',1.2); hold on;
yline(epsilon,'--','$\varepsilon$','Interpreter','latex');
grid on;
set(gca,'TickLabelInterpreter','latex');
xlabel('$t$ [s]','Interpreter','latex');
ylabel('$\|z\|$','Interpreter','latex');
title('Task 2: sliding variable $z = D^\top Q \xi$','Interpreter','latex');

% export figures and save data

figDir = fullfile(codeDir,'..','..','report','figures','task2',tag);
if ~exist(figDir,'dir'), mkdir(figDir); end
dataDir = fullfile(codeDir,'..','data');

figs = {f1,f2,f3,f4,f5};
names = ["q","qdot","e","tau","z"];
for i = 1:numel(figs)
    exportgraphics(figs{i},fullfile(figDir,"task2_" + tag + "_" + names(i) + ".png"),'Resolution',300);
end

save(fullfile(dataDir,"sim_task2_" + tag + ".mat"),'res','q_d','q_0','qdot_0','Kp','Kd','Q','P','rho','epsilon','delta','alpha','T_s','T_f','tau_max');

% summary: RMSE and final error per joint

fprintf('delta = %g (alpha = %.2f), rho = %g, epsilon = %g\n',delta,alpha,rho,epsilon);
for c = 1:2
    E = res.(ctrl_names(c)).e;
    fprintf('%-7s RMSE = [%s]   final e = [%s]\n',ctrl_names(c), ...
        num2str(sqrt(mean(E.^2,2))','%8.4f '),num2str(E(:,end)','%9.1e '));
end

function [tau_sat] = saturation(tau,lower_limit,upper_limit)
    tau_sat = min(max(tau,lower_limit),upper_limit);
end
