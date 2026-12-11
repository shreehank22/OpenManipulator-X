clear;clc;close all;

codeDir = fileparts(mfilename('fullpath'));
addpath(fullfile(codeDir,'generated_dynamics'));

% model parameters

[p,pf] = load_model();
plant_params.p = p;
plant_params.pf = pf;
plant_params.M = @(q) M_fun(q,p);
plant_params.fext = [];

% initial conditions

q_0 = [0.1;0.1;0.1;0];
qdot_0 = [0;0;0;0];

% desired position, velocity and acceleration

qdot_d = [0;0;0;0];
q_d = [0.50;-0.35;0.30;0.15];
qddot_d = [0;0;0;0];

% gains

zeta = [1;1;1;1];
omega_n = [5;5;5;5];
Kp = diag(omega_n.^2);
Kd = diag(2*zeta.*omega_n);

tau_max = 5;

T_s = 0.01; % sampling time
T_f = 10;
N = round(T_f/T_s)+1;
t = zeros(N,1);

q = zeros(4,N+1);
qdot = zeros(4,N+1);
e = zeros(4,N);
tau = zeros(4,N);

x = [q_0;qdot_0];
q(:,1) = q_0;
qdot(:,1) = qdot_0;

% problem 1 loop

for k = 1:N
    t(k) = (k-1)*T_s;
    e(:,k) = q_d - x(1:4);
    tau(:,k) = saturation(inverse_controller(x(1:4),x(5:8),q_d,qdot_d,qddot_d,Kp,Kd,p,pf),-tau_max,tau_max);
    x_next = rk4_step(x,tau(:,k),T_s,t(k),plant_params);
    x = x_next;
    q(:,k+1) = x(1:4);
    qdot(:,k+1) = x(5:8);
end


% plotting

q_plot = q(:,1:N);
qdot_plot = qdot(:,1:N);
q_ref = repmat(q_d,1,N);
tag = "Kp" + Kp(1,1) + "_Kd" + Kd(1,1) + "_Kd34_" + Kd(3,3);

f1 = plot_joints(t,q_plot,q_ref,[],'$q$ [rad]','Task 1: joint positions');
f2 = plot_joints(t,qdot_plot,[],[],'$\dot{q}$ [rad/s]','Task 1: joint velocities');
f3 = plot_joints(t,e,[],[],'$e$ [rad]','Task 1: tracking error');
f4 = plot_joints(t,tau,[],[],'$\tau$ [N m]','Task 1: control torques');

% export figures and save data

figDir = fullfile(codeDir,'..','..','report','figures','task1',tag);
if ~exist(figDir,'dir'), mkdir(figDir); end
dataDir = fullfile(codeDir,'..','data');


exportgraphics(f1,fullfile(figDir,"task1_" + tag + "_q.png"),'Resolution',300);
exportgraphics(f2,fullfile(figDir,"task1_" + tag + "_qdot.png"),'Resolution',300);
exportgraphics(f3,fullfile(figDir,"task1_" + tag + "_e.png"),'Resolution',300);
exportgraphics(f4,fullfile(figDir,"task1_" + tag + "_tau.png"),'Resolution',300);

save(fullfile(dataDir,"sim_task1_" + tag + ".mat"),'t','q','qdot','e','tau','q_d','q_0','qdot_0','Kp','Kd','T_s','T_f','tau_max');

function [tau_sat] = saturation(tau,lower_limit,upper_limit)
    tau_sat = min(max(tau,lower_limit),upper_limit);
end