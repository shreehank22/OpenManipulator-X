clear;clc;close all;

codeDir = fileparts(mfilename('fullpath'));
addpath(fullfile(codeDir,'generated_dynamics'));

% model parameters

[p,pf] = load_model();
plant_params.p = p;
plant_params.pf = pf;
plant_params.M = @(q) M_fun(q,p);

% admittance model (spec 6.4): wn = 10 rad/s, zeta = 1

adm = struct('Md',eye(3),'Dd',20*eye(3),'Kd',100*eye(3));

% inner workspace loop gains (same as Bonus 1)

Kp = diag([25;25;25;25]);
Kd = diag([10;10;10;10]);

tau_max = 5;
k_e = 1000;   % wall stiffness [N/m]
y_wall = 0.03;  % wall position [m]

T_s = 0.001; % sampling time
T_f = 10;
n_sub = 10; % RK4 substeps per sample (spec 6.1)
N = round(T_f/T_s)+1;

% circle of Bonus 1 (spec eq. 2)

w = 2*pi/5;
circ_fun = @(t) [0.20 + 0.05*cos(w*t); 0.05*sin(w*t); 0.10; pi/4];
circ_dot_fun = @(t) [-0.05*w*sin(w*t); 0.05*w*cos(w*t); 0; 0];
circ_ddot_fun = @(t) [-0.05*w^2*cos(w*t); -0.05*w^2*sin(w*t); 0; 0];

q_d = [0.50;-0.35;0.30;0.15];  % Task 1/2 set point

scen_names = ["A","B"];

for s = 1:numel(scen_names)

    % scenario setup (spec 6.3)

    if scen_names(s) == "A"
        q_0 = q_d;
        x_hold = [FK_fun(q_d,p); sum(q_d(2:4))];
        xd_fun = @(t) x_hold;
        xd_dot_fun = @(t) zeros(4,1);
        xd_ddot_fun = @(t) zeros(4,1);
        fext_fun = @(t,q) fext_push(t);
    else
        q_0 = [0;0;0;pi/4];
        xd_fun = circ_fun;
        xd_dot_fun = circ_dot_fun;
        xd_ddot_fun = circ_ddot_fun;
        fext_fun = @(t,q) fext_wall(q,p,k_e,y_wall);
    end
    plant_params.fext = fext_fun;
    qdot_0 = [0;0;0;0];

    t = zeros(N,1);
    q = zeros(4,N+1);
    qdot = zeros(4,N+1);
    pos = zeros(3,N);
    pc_log = zeros(3,N);
    pd = zeros(3,N);
    phi = zeros(1,N);
    phid = zeros(1,N);
    fext = zeros(3,N);
    tau = zeros(4,N);

    x_state = [q_0;qdot_0];
    q(:,1) = q_0;
    qdot(:,1) = qdot_0;

    % admittance state initialized at the actual end-effector position (spec 6.4)
    pc = FK_fun(q_0,p);
    pcdot = zeros(3,1);

    % bonus 2 loop

    for k = 1:N
        t(k) = (k-1)*T_s;
        qk = x_state(1:4);
        xd_k = xd_fun(t(k));
        xd_dot_k = xd_dot_fun(t(k));
        xd_ddot_k = xd_ddot_fun(t(k));

        % ideal force sensor: measured at the sample instant
        fext(:,k) = fext_fun(t(k),qk);

        pos(:,k) = FK_fun(qk,p);
        phi(k) = sum(qk(2:4));
        pd(:,k) = xd_k(1:3);
        phid(k) = xd_k(4);
        pc_log(:,k) = pc;

        [tau_k,pc,pcdot] = admittance_controller(qk,x_state(5:8),xd_k(1:3),xd_dot_k(1:3),xd_ddot_k(1:3),xd_k(4), ...
            fext(:,k),pc,pcdot,adm,Kp,Kd,p,pf,T_s);
        tau(:,k) = saturation(tau_k,-tau_max,tau_max);

        % plant: tau held over the sample, n_sub RK4 substeps, fext re-evaluated at every stage
        h = T_s/n_sub;
        for j = 1:n_sub
            x_state = rk4_step(x_state,tau(:,k),h,t(k)+(j-1)*h,plant_params);
        end
        q(:,k+1) = x_state(1:4);
        qdot(:,k+1) = x_state(5:8);
    end

    res.(scen_names(s)) = struct('t',t,'q',q,'qdot',qdot,'p',pos,'pc',pc_log,'pd',pd, ...
        'phi',phi,'phid',phid,'fext',fext,'tau',tau,'q_0',q_0);
end

% metrics and comparison with the steady-state predictions (spec 6.4 item 3)

A = res.A;
idxA = A.t >= 5 - 1e-9 & A.t < 6 - 1e-9;  % last second of the push
ptil_ss = mean(A.p(:,idxA) - A.pd(:,idxA),2);
ptil_pred = adm.Kd\[0;0;-2];
fprintf('Scenario A\n');
fprintf('  p~ss sim  (5-6 s mean) = [%s] mm\n',num2str(1e3*ptil_ss','%.3f '));
fprintf('  p~ss pred (Kd\\f)       = [%s] mm\n',num2str(1e3*ptil_pred','%.3f '));
fprintf('  |p - pc| max during push = %.3f mm\n',1e3*max(vecnorm(A.p(:,idxA) - A.pc(:,idxA))));
fprintf('  final |p - pd| (t = 10 s) = %.3f mm\n',1e3*norm(A.p(:,end) - A.pd(:,end)));
fprintf('  max |tau| per joint = [%s] N m\n',num2str(max(abs(A.tau),[],2)','%.3f '));

B = res.B;
idxB = B.t >= 7.5 - 1e-9;
rmseB = sqrt(mean(vecnorm(B.p(:,idxB) - B.pd(:,idxB)).^2));
pen = B.p(2,:) - y_wall;
[pen_max,kpen] = max(pen);
[fpeak,kf] = max(abs(B.fext(2,:)));
[~,ktop] = min(abs(B.t - 6.25));  % top of the circle in the second revolution (pd_y = 0.05)
delta_pred = adm.Kd(2,2)*(0.05 - y_wall)/(adm.Kd(2,2) + k_e);
fprintf('Scenario B\n');
fprintf('  RMSE 7.5-10 s (vs pd)   = %.3f mm\n',1e3*rmseB);
fprintf('  max penetration         = %.3f mm at t = %.2f s\n',1e3*pen_max,B.t(kpen));
fprintf('  peak contact force      = %.3f N at t = %.2f s\n',fpeak,B.t(kf));
fprintf('  at t = 6.25 s (top)     : penetration = %.3f mm, force = %.3f N\n',1e3*pen(ktop),abs(B.fext(2,ktop)));
fprintf('  quasi-static prediction : penetration = %.3f mm, force = %.3f N\n',1e3*delta_pred,k_e*delta_pred);
fprintf('  max |tau| per joint = [%s] N m\n',num2str(max(abs(B.tau),[],2)','%.3f '));

% plotting

tag = "Kp" + Kp(1,1) + "_Kd" + Kd(1,1) + "_Ts" + T_s;
plab = {'$x$ [m]','$y$ [m]','$z$ [m]','$\phi$ [rad]'};
ptiles = {'$x$','$y$','$z$','$\phi$'};

figDir = fullfile(codeDir,'..','..','report','figures','bonus2',tag);
if ~exist(figDir,'dir'), mkdir(figDir); end
dataDir = fullfile(codeDir,'..','data');

for s = 1:numel(scen_names)
    R = res.(scen_names(s));
    sname = "Scenario " + scen_names(s);
    nanrow = nan(1,numel(R.t));

    % p, p_d, p_c per axis, and phi with phi_d in the fourth tile
    f1 = plot_joints(R.t,[R.p; R.phi],{[R.pd; R.phid],[R.pc; nanrow]},[],plab, ...
        "Bonus 2, " + sname + ": end-effector position and pitch",{'actual','desired','compliant $p_c$'},ptiles);

    f2 = figure('Name',"Bonus 2 " + sname + ": fext",'Units','inches','Position',[1 1 7 3]);
    theme(f2,'light');
    plot(R.t,R.fext,'LineWidth',1.2);
    grid on;
    set(gca,'TickLabelInterpreter','latex');
    xlabel('$t$ [s]','Interpreter','latex');
    ylabel('$f_{ext}$ [N]','Interpreter','latex');
    legend('$f_x$','$f_y$','$f_z$','Location','best','Interpreter','latex');
    title("Bonus 2, " + sname + ": external force",'Interpreter','latex');

    f3 = plot_joints(R.t,R.tau,[],[],'$\tau$ [N m]',"Bonus 2, " + sname + ": control torques");

    figs = {f1,f2,f3};
    names = ["p","fext","tau"];

    if scen_names(s) == "B"
        f4 = figure('Name','Bonus 2 Scenario B: x-y path','Units','inches','Position',[1 1 4.5 4.5]);
        theme(f4,'light');
        th = linspace(0,2*pi,400);
        plot(R.p(1,:),R.p(2,:),'LineWidth',1.2); hold on;
        plot(0.20 + 0.05*cos(th),0.05*sin(th),'--','LineWidth',1.2);
        yline(y_wall,'k-','LineWidth',1.5);
        plot(R.p(1,1),R.p(2,1),'o','MarkerSize',6,'LineWidth',1.2);
        plot(R.p(1,kpen),R.p(2,kpen),'x','MarkerSize',9,'LineWidth',1.5);
        axis equal; grid on;
        set(gca,'TickLabelInterpreter','latex');
        xlabel('$x$ [m]','Interpreter','latex');
        ylabel('$y$ [m]','Interpreter','latex');
        legend('end effector','desired circle','wall','start', ...
            sprintf('max penetration %.2f mm',1e3*pen_max),'Location','best','Interpreter','latex');
        title('Bonus 2, Scenario B: end-effector path','Interpreter','latex');
        figs{end+1} = f4;
        names(end+1) = "xy";
    end

    for i = 1:numel(figs)
        exportgraphics(figs{i},fullfile(figDir,"bonus2_" + tag + "_" + scen_names(s) + "_" + names(i) + ".png"),'Resolution',300);
    end
end

% export data

save(fullfile(dataDir,"sim_bonus2_" + tag + ".mat"),'res','adm','Kp','Kd','T_s','T_f','n_sub','tau_max','k_e','y_wall','w','q_d', ...
    'ptil_ss','ptil_pred','rmseB','pen_max','fpeak','delta_pred');

% external force models (spec 6.3)

function f = fext_push(t)
    % Scenario A: constant downward push for 2 <= t < 6 s
    if t >= 2 && t < 6
        f = [0;0;-2];
    else
        f = [0;0;0];
    end
end

function f = fext_wall(q,p,k_e,y_wall)
    % Scenario B: one-sided spring wall at p_y = y_wall, pushing along -y only
    pos = FK_fun(q,p);
    if pos(2) > y_wall
        f = [0;-k_e*(pos(2) - y_wall);0];
    else
        f = [0;0;0];
    end
end

function [tau_sat] = saturation(tau,lower_limit,upper_limit)
    tau_sat = min(max(tau,lower_limit),upper_limit);
end
