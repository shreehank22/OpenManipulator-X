clear;clc;close all;

codeDir = fileparts(mfilename('fullpath'));
addpath(fullfile(codeDir,'generated_dynamics'));

% model parameters

[p,pf] = load_model();
plant_params.p = p;
plant_params.pf = pf;
plant_params.M = @(q) M_fun(q,p);
plant_params.fext = [];

% initial conditions (spec 6.2)

q_0 = [0;0;0;pi/4];
qdot_0 = [0;0;0;0];

% desired trajectory: horizontal circle, gripper pitched 45 deg down (spec eq. 2)

w = 2*pi/5;
xd_fun = @(t) [0.20 + 0.05*cos(w*t); 0.05*sin(w*t); 0.10; pi/4];
xd_dot_fun = @(t) [-0.05*w*sin(w*t); 0.05*w*cos(w*t); 0; 0];
xd_ddot_fun= @(t) [-0.05*w^2*cos(w*t); -0.05*w^2*sin(w*t); 0; 0];

% gains (wn = 5, zeta = 1, same design rule as Task 1)

Kp = diag([25;25;25;25]);
Kd = diag([10;10;10;10]);

tau_max = 5;

T_s = 0.01; % sampling time
T_f = 10;
N = round(T_f/T_s)+1;
t = zeros(N,1);

q = zeros(4,N+1);
qdot = zeros(4,N+1);
x = zeros(4,N);
xd = zeros(4,N);
e = zeros(4,N);
tau = zeros(4,N);
detJ = zeros(1,N);

x_state = [q_0;qdot_0];
q(:,1) = q_0;
qdot(:,1) = qdot_0;

% bonus 1 loop

for k = 1:N
    t(k) = (k-1)*T_s;
    xd(:,k) = xd_fun(t(k));
    [tau_k,x(:,k),e(:,k)] = workspace_controller(x_state(1:4),x_state(5:8),xd(:,k),xd_dot_fun(t(k)),xd_ddot_fun(t(k)),Kp,Kd,p,pf);
    tau(:,k) = saturation(tau_k,-tau_max,tau_max);
    detJ(k) = det(analytic_jacobian(x_state(1:4),p));
    x_next = rk4_step(x_state,tau(:,k),T_s,t(k),plant_params);
    x_state = x_next;
    q(:,k+1) = x_state(1:4);
    qdot(:,k+1) = x_state(5:8);
end

% metrics: position RMSE over the second revolution (5 <= t <= 10 s)

idx = t >= 5 - 1e-9;
pos_err = vecnorm(e(1:3,:));
rmse_rev2 = sqrt(mean(pos_err(idx).^2));

fprintf('position RMSE over 5-10 s = %.3e m (%.3f mm)\n',rmse_rev2,1e3*rmse_rev2);
fprintf('initial position error    = %.3f mm\n',1e3*pos_err(1));
fprintf('max |tau| per joint       = [%s] N m\n',num2str(max(abs(tau),[],2)','%.3f '));
fprintf('det Ja: min = %.4e, max = %.4e\n',min(detJ),max(detJ));

% plotting

tag = "Kp" + Kp(1,1) + "_Kd" + Kd(1,1) + "_Ts" + T_s;
xlab = {'$x$ [m]','$y$ [m]','$z$ [m]','$\phi$ [rad]'};
xtiles = {'$x$','$y$','$z$','$\phi$'};
elab = {'$e_x$ [m]','$e_y$ [m]','$e_z$ [m]','$e_\phi$ [rad]'};

f1 = plot_joints(t,x,xd,[],xlab,'Bonus 1: workspace coordinates',{'$x$','$x_d$'},xtiles);

f2 = figure('Name','Bonus 1: x-y path','Units','inches','Position',[1 1 4.5 4.5]);
theme(f2,'light');
th = linspace(0,2*pi,400);
plot(x(1,:),x(2,:),'LineWidth',1.2); hold on;
plot(0.20 + 0.05*cos(th),0.05*sin(th),'--','LineWidth',1.2);
plot(x(1,1),x(2,1),'o','MarkerSize',6,'LineWidth',1.2);
axis equal; grid on;
set(gca,'TickLabelInterpreter','latex');
xlabel('$x$ [m]','Interpreter','latex');
ylabel('$y$ [m]','Interpreter','latex');
legend('end effector','desired circle','start','Location','best','Interpreter','latex');
title('Bonus 1: end-effector path','Interpreter','latex');

f3 = plot_joints(t,e,[],[],elab, ...
    sprintf('Bonus 1: tracking error (RMSE$_{5-10\\,s}$ = %.3f mm)',1e3*rmse_rev2),[],xtiles);
f4 = plot_joints(t,q(:,1:N),[],[],'$q$ [rad]','Bonus 1: joint positions');
f5 = plot_joints(t,tau,[],[],'$\tau$ [N m]','Bonus 1: control torques');

f6 = figure('Name','Bonus 1: det Ja','Units','inches','Position',[1 1 7 3]);
theme(f6,'light');
plot(t,detJ,'LineWidth',1.2);
grid on;
set(gca,'TickLabelInterpreter','latex');
xlabel('$t$ [s]','Interpreter','latex');
ylabel('$\det J_a$','Interpreter','latex');
title('Bonus 1: distance from singular configurations','Interpreter','latex');

% export figures and save data

figDir = fullfile(codeDir,'..','..','report','figures','bonus1',tag);
if ~exist(figDir,'dir'), mkdir(figDir); end
dataDir = fullfile(codeDir,'..','data');

figs = {f1,f2,f3,f4,f5,f6};
names = ["x","xy","e","q","tau","detJ"];
for i = 1:numel(figs)
    exportgraphics(figs{i},fullfile(figDir,"bonus1_" + tag + "_" + names(i) + ".png"),'Resolution',300);
end

save(fullfile(dataDir,"sim_bonus1_" + tag + ".mat"),'t','q','qdot','x','xd','e','tau','detJ','rmse_rev2','q_0','qdot_0','Kp','Kd','T_s','T_f','tau_max','w');

function [tau_sat] = saturation(tau,lower_limit,upper_limit)
    tau_sat = min(max(tau,lower_limit),upper_limit);
end
