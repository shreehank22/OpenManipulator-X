clear;clc;close all;

codeDir = fileparts(mfilename('fullpath'));
addpath(fullfile(codeDir,'generated_dynamics'));

% model parameters

[p,pf] = load_model();
cfg.plant.p = p;
cfg.plant.pf = pf;
cfg.plant.M = @(q) M_fun(q,p);
cfg.p = p;
cfg.pf = pf;

% impedance gains (spec 6.5)

K = diag([100;100;100;1]);
D = diag([2;2;2;0.01]);
D20 = diag([20;20;20;0.01]);  % rerun of Scenario A (spec 6.5)

cfg.tau_max = 5;
cfg.k_e = 1000;   % wall stiffness [N/m]
cfg.y_wall = 0.03;  % wall position [m]
cfg.T_f = 10;
cfg.n_sub = 10; % RK4 substeps per sample (spec 6.1)
cfg.q_d = [0.50;-0.35;0.30;0.15];  % Task 1/2 set point
cfg.w = 2*pi/5;

T_s = 0.01; % sampling time

% main runs: both scenarios with the spec gains

scen_names = ["A","B"];
for s = 1:numel(scen_names)
    res.(scen_names(s)) = run_sim(scen_names(s),K,D,T_s,cfg,true);
end

% same runs without friction compensation (spec 6.5 item 4)

for s = 1:numel(scen_names)
    resNF.(scen_names(s)) = run_sim(scen_names(s),K,D,T_s,cfg,false);
end

% rerun of Scenario A with D = diag(20,20,20,0.01) at two sampling times

Ts_rerun = [0.01, 0.001];
rerun = cell(1,numel(Ts_rerun));
for i = 1:numel(Ts_rerun)
    rerun{i} = run_sim("A",K,D20,Ts_rerun(i),cfg,true);
end

% metrics and comparison with the steady-state predictions (spec 6.5 item 3)

A = res.A;
idxA = A.t >= 5 - 1e-9 & A.t < 6 - 1e-9;  % last second of the push
ptil_ss = mean(A.p(:,idxA) - A.pd(:,idxA),2);
ptil_pred = K(1:3,1:3)\[0;0;-2];
idxPush = A.t >= 2 - 1e-9 & A.t < 6 - 1e-9;
z_ss = A.pd(3,1) + ptil_pred(3);
os_z = 100*(z_ss - min(A.p(3,idxPush)))/abs(ptil_pred(3));
fprintf('Scenario A (D = %g, Ts = %g)\n',D(1,1),T_s);
fprintf('  p~ss sim  (5-6 s mean) = [%s] mm\n',num2str(1e3*ptil_ss','%.3f '));
fprintf('  p~ss pred (K\\f)        = [%s] mm\n',num2str(1e3*ptil_pred','%.3f '));
fprintf('  z overshoot after push on = %.1f %%\n',os_z);
fprintf('  final |p - pd| (t = 10 s) = %.3f mm\n',1e3*norm(A.p(:,end) - A.pd(:,end)));
fprintf('  max |e_phi| = %.4f rad\n',max(abs(A.phi - A.phid)));
fprintf('  max |tau| per joint = [%s] N m\n',num2str(max(abs(A.tau),[],2)','%.3f '));

B = res.B;
idxB = B.t >= 7.5 - 1e-9;
rmseB = sqrt(mean(vecnorm(B.p(:,idxB) - B.pd(:,idxB)).^2));
pen = B.p(2,:) - cfg.y_wall;
[pen_max,kpen] = max(pen);
[fpeak,kf] = max(abs(B.fext(2,:)));
[~,ktop] = min(abs(B.t - 6.25));  % top of the circle in the second revolution (pd_y = 0.05)
delta_pred = K(2,2)*(0.05 - cfg.y_wall)/(K(2,2) + cfg.k_e);
fprintf('Scenario B (D = %g, Ts = %g)\n',D(1,1),T_s);
fprintf('  RMSE 7.5-10 s (vs pd)   = %.3f mm\n',1e3*rmseB);
fprintf('  max penetration         = %.3f mm at t = %.2f s\n',1e3*pen_max,B.t(kpen));
fprintf('  peak contact force      = %.3f N at t = %.2f s\n',fpeak,B.t(kf));
fprintf('  at t = 6.25 s (top)     : penetration = %.3f mm, force = %.3f N\n',1e3*pen(ktop),abs(B.fext(2,ktop)));
fprintf('  quasi-static prediction : penetration = %.3f mm, force = %.3f N\n',1e3*delta_pred,cfg.k_e*delta_pred);
fprintf('  max |tau| per joint = [%s] N m\n',num2str(max(abs(B.tau),[],2)','%.3f '));

fprintf('Scenario A rerun, D = diag(%g,%g,%g,%g)\n',diag(D20));
for i = 1:numel(Ts_rerun)
    R = rerun{i};
    idx2 = R.t >= 2 - 1e-9;
    sat = mean(any(abs(R.tau) >= cfg.tau_max - 1e-9,1));
    fprintf('  Ts = %-6g: finished = %d, max|p - pd| after 2 s = %.3f mm, max|e_phi| = %.4f rad, saturated samples = %.1f %%\n', ...
        Ts_rerun(i),R.finished,1e3*max(vecnorm(R.p(:,idx2) - R.pd(:,idx2))),max(abs(R.phi - R.phid)),100*sat);
end

% friction compensation on vs off (spec 6.5 item 4)

fprintf('Friction compensation (D = %g, Ts = %g)\n',D(1,1),T_s);
fprintf('  %-6s | A: p~ss_z [mm]  z OS [%%]  max|p-pd| 8-10 s [mm] | B: RMSE [mm]  max pen [mm]  peak f [N]  pen top [mm]\n','');
runs = {res,resNF};
run_names = ["on","off"];
for i = 1:2
    Ri = runs{i}.A;
    ptz = mean(Ri.p(3,idxA) - Ri.pd(3,idxA));
    osz = 100*(z_ss - min(Ri.p(3,idxPush)))/abs(ptil_pred(3));
    idx8 = Ri.t >= 8 - 1e-9;
    res8 = max(vecnorm(Ri.p(:,idx8) - Ri.pd(:,idx8)));
    Rb = runs{i}.B;
    rmse_i = sqrt(mean(vecnorm(Rb.p(:,idxB) - Rb.pd(:,idxB)).^2));
    pen_i = Rb.p(2,:) - cfg.y_wall;
    fprintf('  %-6s |    %8.3f      %6.1f        %8.3f           |    %6.3f       %6.3f       %6.3f       %6.3f\n', ...
        run_names(i),1e3*ptz,osz,1e3*res8,1e3*rmse_i,1e3*max(pen_i),max(abs(Rb.fext(2,:))),1e3*pen_i(ktop));
end

% plotting

tag ="K" + K(1,1) + "_D" + D(1,1) + "_Ts" + T_s;
plab = {'$x$ [m]','$y$ [m]','$z$ [m]','$\phi$ [rad]'};
ptiles = {'$x$','$y$','$z$','$\phi$'};

figDir = fullfile(codeDir,'..','..','report','figures','bonus3',tag);
if ~exist(figDir,'dir'), mkdir(figDir); end
dataDir = fullfile(codeDir,'..','data');

for s = 1:numel(scen_names)
    R = res.(scen_names(s));
    sname = "Scenario " + scen_names(s);

    % p, p_d per axis, and phi with phi_d in the fourth tile
    f1 = plot_joints(R.t,[R.p; R.phi],[R.pd; R.phid],[],plab, ...
        "Bonus 3, " + sname + ": end-effector position and pitch",{'actual','desired'},ptiles);

    f2 = figure('Name',"Bonus 3 " + sname + ": fext",'Units','inches','Position',[1 1 7 3]);
    theme(f2,'light');
    plot(R.t,R.fext,'LineWidth',1.2);
    grid on;
    set(gca,'TickLabelInterpreter','latex');
    xlabel('$t$ [s]','Interpreter','latex');
    ylabel('$f_{ext}$ [N]','Interpreter','latex');
    legend('$f_x$','$f_y$','$f_z$','Location','best','Interpreter','latex');
    title("Bonus 3, " + sname + ": external force",'Interpreter','latex');

    f3 = plot_joints(R.t,R.tau,[],[],'$\tau$ [N m]',"Bonus 3, " + sname + ": control torques");
    if max(abs(R.tau(1,:))) < 1e-6   % joint 1 unloaded (Scenario A): show it as zero, not rounding noise
        ylim(nexttile(findobj(f3,'Type','tiledlayout'),1),[-0.1 0.1]);
    end

    figs = {f1,f2,f3};
    names = ["p","fext","tau"];

    if scen_names(s) == "B"
        f4 = figure('Name','Bonus 3 Scenario B: x-y path','Units','inches','Position',[1 1 4.5 4.5]);
        theme(f4,'light');
        th = linspace(0,2*pi,400);
        plot(R.p(1,:),R.p(2,:),'LineWidth',1.2); hold on;
        plot(0.20 + 0.05*cos(th),0.05*sin(th),'--','LineWidth',1.2);
        yline(cfg.y_wall,'k-','LineWidth',1.5);
        plot(R.p(1,1),R.p(2,1),'o','MarkerSize',6,'LineWidth',1.2);
        plot(R.p(1,kpen),R.p(2,kpen),'x','MarkerSize',9,'LineWidth',1.5);
        axis equal; grid on;
        set(gca,'TickLabelInterpreter','latex');
        xlabel('$x$ [m]','Interpreter','latex');
        ylabel('$y$ [m]','Interpreter','latex');
        legend('end effector','desired circle','wall','start', ...
            sprintf('max penetration %.2f mm',1e3*pen_max),'Location','best','Interpreter','latex');
        title('Bonus 3, Scenario B: end-effector path','Interpreter','latex');
        figs{end+1} = f4;
        names(end+1) = "xy";
    end

    for i = 1:numel(figs)
        exportgraphics(figs{i},fullfile(figDir,"bonus3_" + tag + "_" + scen_names(s) + "_" + names(i) + ".png"),'Resolution',300);
    end
end

% D = 20 rerun: z, phi and max |tau| for both sampling times

f5 = figure('Name','Bonus 3: D = 20 rerun','Units','inches','Position',[1 1 7 6]);
theme(f5,'light');
tl = tiledlayout(f5,3,1);
styles = {'-','-'};
ylabs = {'$z$ [m]','$\phi$ [rad]','$\max_i |\tau_i|$ [N m]'};
for r = 1:3
    nexttile(tl);
    for i = 1:numel(Ts_rerun)
        R = rerun{i};
        switch r
            case 1, y = R.p(3,:);
            case 2, y = R.phi;
            case 3, y = max(abs(R.tau),[],1);
        end
        plot(R.t,y,styles{i},'LineWidth',1.0); hold on;
    end
    if r == 1, plot(rerun{2}.t,rerun{2}.pd(3,:),'--k','LineWidth',1.0); end
    if r == 2, plot(rerun{2}.t,rerun{2}.phid,'--k','LineWidth',1.0); end
    if r == 3, yline(cfg.tau_max,':k'); end
    grid on;
    set(gca,'TickLabelInterpreter','latex');
    xlabel('$t$ [s]','Interpreter','latex');
    ylabel(ylabs{r},'Interpreter','latex');
    if r == 1
        legend("$T_s$ = " + string(Ts_rerun),'Location','best','Interpreter','latex');
    end
end
title(tl,sprintf('Bonus 3, Scenario A with $D = \\mathrm{diag}(%g,%g,%g,%g)$',diag(D20)),'Interpreter','latex');
exportgraphics(f5,fullfile(figDir,"bonus3_" + tag + "_A_D20_rerun.png"),'Resolution',300);

% friction compensation on vs off: A (x and z) and B (y and f_y)

f6 = figure('Name','Bonus 3: friction compensation','Units','inches','Position',[1 1 7 4.5]);
theme(f6,'light');
tl = tiledlayout(f6,2,2);
panels = {"A",1,'$x$ [m]','Scenario A: $x$'; "A",3,'$z$ [m]','Scenario A: $z$'; ...
          "B",2,'$y$ [m]','Scenario B: $y$'; "B",0,'$f_y$ [N]','Scenario B: $f_y$'};
for r = 1:size(panels,1)
    nexttile(tl);
    sc = panels{r,1}; row = panels{r,2};
    for i = 1:2
        Ri = runs{i}.(sc);
        if row == 0, y = Ri.fext(2,:); else, y = Ri.p(row,:); end
        plot(Ri.t,y,'LineWidth',1.0); hold on;
    end
    if row > 0, plot(res.(sc).t,res.(sc).pd(row,:),'--k','LineWidth',1.0); end
    grid on;
    set(gca,'TickLabelInterpreter','latex');
    xlabel('$t$ [s]','Interpreter','latex');
    ylabel(panels{r,3},'Interpreter','latex');
    title(panels{r,4},'Interpreter','latex');
    if r == 1
        legend('$F_v\dot q$ compensated','not compensated','desired','Location','best','Interpreter','latex');
    end
end
title(tl,'Bonus 3: effect of friction compensation','Interpreter','latex');
exportgraphics(f6,fullfile(figDir,"bonus3_" + tag + "_friction.png"),'Resolution',300);

% export data

save(fullfile(dataDir,"sim_bonus3_" + tag + ".mat"),'res','resNF','rerun','Ts_rerun','K','D','D20','T_s','cfg', ...
    'ptil_ss','ptil_pred','os_z','rmseB','pen_max','fpeak','delta_pred');

% one closed-loop simulation with the impedance controller

function R = run_sim(scen,K,D,T_s,cfg,comp_fric)
    p = cfg.p; pf = cfg.pf;
    w = cfg.w;
    plant_params = cfg.plant;

    % scenario setup (spec 6.3)
    if scen == "A"
        q_0 = cfg.q_d;
        x_hold = [FK_fun(cfg.q_d,p); sum(cfg.q_d(2:4))];
        xd_fun = @(t) x_hold;
        xd_dot_fun = @(t) zeros(4,1);
        xd_ddot_fun = @(t) zeros(4,1);
        fext_fun = @(t,q) fext_push(t);
    else
        q_0 = [0;0;0;pi/4];
        xd_fun = @(t) [0.20 + 0.05*cos(w*t); 0.05*sin(w*t); 0.10; pi/4];
        xd_dot_fun = @(t) [-0.05*w*sin(w*t); 0.05*w*cos(w*t); 0; 0];
        xd_ddot_fun = @(t) [-0.05*w^2*cos(w*t); -0.05*w^2*sin(w*t); 0; 0];
        fext_fun = @(t,q) fext_wall(q,p,cfg.k_e,cfg.y_wall);
    end
    plant_params.fext = fext_fun;

    N = round(cfg.T_f/T_s)+1;
    t = (0:N-1)'*T_s;
    q = nan(4,N+1);
    qdot = nan(4,N+1);
    pos = nan(3,N);
    pd = nan(3,N);
    phi = nan(1,N);
    phid = nan(1,N);
    fext = nan(3,N);
    tau = nan(4,N);

    x_state = [q_0;zeros(4,1)];
    q(:,1) = q_0;
    qdot(:,1) = zeros(4,1);
    finished = true;

    h = T_s/cfg.n_sub;
    for k = 1:N
        qk = x_state(1:4);
        xd_k = xd_fun(t(k));

        % force logged for plotting only: the impedance controller does not measure it
        fext(:,k) = fext_fun(t(k),qk);
        pos(:,k) = FK_fun(qk,p);
        phi(k) = sum(qk(2:4));
        pd(:,k) = xd_k(1:3);
        phid(k) = xd_k(4);

        tau_k = impedance_controller(qk,x_state(5:8),xd_k,xd_dot_fun(t(k)),xd_ddot_fun(t(k)),K,D,p,pf,comp_fric);
        tau(:,k) = min(max(tau_k,-cfg.tau_max),cfg.tau_max);

        % plant: tau held over the sample, n_sub RK4 substeps, fext re-evaluated at every stage
        for j = 1:cfg.n_sub
            x_state = rk4_step(x_state,tau(:,k),h,t(k)+(j-1)*h,plant_params);
        end
        if any(~isfinite(x_state))
            finished = false;  % diverged: stop and leave the rest as NaN
            break;
        end
        q(:,k+1) = x_state(1:4);
        qdot(:,k+1) = x_state(5:8);
    end

    R = struct('t',t,'q',q,'qdot',qdot,'p',pos,'pd',pd,'phi',phi,'phid',phid, ...
        'fext',fext,'tau',tau,'q_0',q_0,'T_s',T_s,'K',K,'D',D,'finished',finished,'comp_fric',comp_fric);
end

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
