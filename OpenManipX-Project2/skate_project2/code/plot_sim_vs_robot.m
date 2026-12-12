% Robot run plotted together with the simulation for the same gains (spec 4.7, 4.8)
% plot_sim_vs_robot(task, fname): task is 1 or 2, fname the robot run's .mat file
% (with no fname, the newest robot_task<task>_*.mat in data/).
%
% The simulation reuses the robot run's controller exactly: the same gains, the
% half viscous term pf_ctrl, the Coulomb compensation Fc_hat.*tanh(e/e0), the
% torque limit, Ts and (Task 2) Q, rho and epsilon. It starts from the measured
% q(0) of the run, at rest. The plant is the identified model (M, C, G from p)
% with the joint friction of the Coulomb refit (Section VI-E of the report),
% Fc_plant.*tanh(qdot/eps_plant), in place of the viscous pf that stands in for
% it. Without friction in the plant, the high-gain compensation Fc_hat.*tanh(e/e0)
% has nothing to balance and makes joints 3-4 chatter, which the robot does not.
% The torque is held over each sample, and the plant is integrated with n_sub
% RK4 steps per sample, since the friction makes it stiff.

function plot_sim_vs_robot(task, fname)

    Fc_plant  = [0.03; 0.16; 0.11; 0.05];   % N m, Coulomb refit of the identification data
    eps_plant = 0.05;                       % rad/s, smoothing of the plant friction
    n_sub     = 10;                         % RK4 steps per sample

    codeDir = fileparts(mfilename('fullpath'));
    addpath(fullfile(codeDir,'generated_dynamics'));
    dataDir = fullfile(codeDir,'..','data');
    pre = "robot_task" + task + "_";

    if nargin < 2 || isempty(fname)
        runs = dir(fullfile(dataDir,pre + "*.mat"));
        if isempty(runs), error("No %s*.mat file in %s",pre,dataDir); end
        [~,iNew] = max([runs.datenum]);
        fname = fullfile(runs(iNew).folder,runs(iNew).name);
    end
    R = load(fname);
    fprintf("Robot run %s\n",fname);

    % robot data, commanded samples only
    idx = 1:R.kLast;
    t = R.t(idx); q_r = R.q(:,idx); qd_r = R.qdot_hat(:,idx);
    e_r = R.e(:,idx); tau_r = R.tau(:,idx); tau_meas = R.tau_meas(:,idx);
    N = R.kLast; Ts = R.t_sample;

    % ---- simulation with the robot's controller ----
    p = R.p;
    zero4 = zeros(4,1);
    x = [R.q_0; zero4];
    q_s = zeros(4,N); qd_s = zeros(4,N); e_s = zeros(4,N); tau_s = zeros(4,N);
    for k = 1:N
        q_s(:,k) = x(1:4); qd_s(:,k) = x(5:8);
        e_s(:,k) = R.q_d - x(1:4);
        if task == 1
            tau_k = inverse_controller(x(1:4),x(5:8),R.q_d,zero4,zero4,R.Kp,R.Kd,p,R.pf_ctrl);
        else
            tau_k = robust_controller(x(1:4),x(5:8),R.q_d,zero4,zero4,R.Kp,R.Kd,R.Q,R.rho,R.epsilon,p,R.pf_ctrl);
        end
        tau_k = tau_k + R.use_Fc*R.Fc_hat.*tanh(e_s(:,k)/R.e0);
        tau_s(:,k) = min(max(tau_k,-R.tau_max),R.tau_max);
        h = Ts/n_sub;
        f = @(x) [x(5:8); M_fun(x(1:4),p) \ (tau_s(:,k) - C_fun(x(1:4),x(5:8),p)*x(5:8) ...
                  - G_fun(x(1:4),p) - Fc_plant.*tanh(x(5:8)/eps_plant))];
        for j = 1:n_sub
            k1 = f(x); k2 = f(x + h/2*k1); k3 = f(x + h/2*k2); k4 = f(x + h*k3);
            x = x + h/6*(k1 + 2*k2 + 2*k3 + k4);
        end
    end
    t_s = (0:N-1)*Ts;

    % ---- metrics ----
    rmse_r = sqrt(mean(e_r.^2,2)); rmse_s = sqrt(mean(e_s.^2,2));
    fprintf("  RMSE  robot = [%s] rad\n",num2str(rmse_r','%.4f '));
    fprintf("  RMSE  sim   = [%s] rad\n",num2str(rmse_s','%.4f '));
    fprintf("  final robot = [%s] rad\n",num2str(e_r(:,end)','%.4f '));
    fprintf("  final sim   = [%s] rad\n",num2str(e_s(:,end)','%.4f '));
    fprintf("  max |tau| sim = [%s] N m, saturated samples = [%s]\n", ...
        num2str(max(abs(tau_s),[],2)','%.2f '),num2str(sum(abs(tau_s) >= R.tau_max - 1e-9,2)'));

    % ---- figures, saved next to the robot run's figures ----
    [~,name] = fileparts(fname); name = string(name);
    stamp = extractAfter(name,strlength(name) - 15);
    tag = extractBetween(name,pre,"_" + string(R.stopFlag) + "_" + stamp);
    figDir = fullfile(codeDir,'..','..','report','figures',"task" + task + "_robot",tag);
    if ~exist(figDir,'dir'), mkdir(figDir); end
    base = "task" + task + "_robot_" + tag + "_" + stamp + "_simcmp";
    T = "Task " + task + ": ";

    f1 = overlay(t,q_r,t_s,q_s,R.q_d,'$q$ [rad]',T + "joint positions, robot and simulation");
    f2 = overlay(t,qd_r,t_s,qd_s,[],'$\dot{q}$ [rad/s]',T + "joint velocities, robot and simulation");
    f3 = overlay(t,e_r,t_s,e_s,[],'$e$ [rad]',T + "tracking error, robot and simulation");
    f4 = overlay(t,tau_r,t_s,tau_s,[],'$\tau$ [N m]',T + "torques, robot and simulation",tau_meas);

    figs = {f1,f2,f3,f4}; names = ["q","qdot","e","tau"];
    for i = 1:numel(figs)
        exportgraphics(figs{i},fullfile(figDir,base + "_" + names(i) + ".png"),'Resolution',300);
    end
    fprintf("  figures saved to %s\n",figDir);

    save(fullfile(dataDir,"simcmp_task" + task + "_" + tag + "_" + stamp + ".mat"), ...
        't_s','q_s','qd_s','e_s','tau_s','rmse_s','rmse_r');
end

function fig = overlay(t,y,ts,ys,yd,ylab,ttl,ymeas)
    % one tile per joint: robot (solid), simulation (dashed), optional desired
    % constant, and for the torques also the torque from the measured current
    fig = figure('Name',ttl,'Units','inches','Position',[1 1 7 4.5],'Visible','off');
    theme(fig,'light');
    tl = tiledlayout(fig,2,2);
    for i = 1:4
        nexttile(tl);
        h = []; leg = {};
        if nargin >= 8
            h(end+1) = plot(t,ymeas(i,:),'Color',[0.6 0.6 0.6],'LineWidth',1.0); hold on;
            leg{end+1} = 'robot (from current)';
            leg_r = 'robot (commanded)';
        else
            leg_r = 'robot';
        end
        h(end+1) = plot(t,y(i,:),'LineWidth',1.2,'Color',[0 0.447 0.741]); hold on;
        leg{end+1} = leg_r;
        h(end+1) = plot(ts,ys(i,:),'--','LineWidth',1.2,'Color',[0.85 0.325 0.098]);
        leg{end+1} = 'simulation';
        if ~isempty(yd)
            h(end+1) = yline(yd(i),':','LineWidth',1.2); leg{end+1} = 'desired';
        end
        grid on;
        set(gca,'TickLabelInterpreter','latex');
        xlabel('$t$ [s]','Interpreter','latex');
        ylabel(ylab,'Interpreter','latex');
        title("Joint " + i,'Interpreter','latex');
        if i == 1
            legend(h,leg,'Location','best','Interpreter','latex');
        end
    end
    title(tl,ttl,'Interpreter','latex');
end
