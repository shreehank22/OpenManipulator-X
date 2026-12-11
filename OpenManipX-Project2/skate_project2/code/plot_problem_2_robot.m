% Plots of a Task 2 robot run saved by problem_2_robot.m (spec 4.8)
% plot_problem_2_robot(fname): fname is the run's .mat file; with no argument, the newest run in data/

function plot_problem_2_robot(fname)

    codeDir = fileparts(mfilename('fullpath'));
    dataDir = fullfile(codeDir,'..','data');

    if nargin < 1 || isempty(fname)
        runs = dir(fullfile(dataDir,'robot_task2_*.mat'));
        if isempty(runs), error("No robot_task2_*.mat file in %s",dataDir); end
        [~,iNew] = max([runs.datenum]);
        fname = fullfile(runs(iNew).folder,runs(iNew).name);
    end
    R = load(fname);
    fprintf("Plotting %s\n",fname);

    % run name and time stamp from the file name: robot_task2_<tag>_<stopFlag>_<stamp>.mat
    [~,name] = fileparts(fname);
    name = string(name);
    stamp = extractAfter(name,strlength(name) - 15);
    tag = extractBetween(name,"robot_task2_","_" + string(R.stopFlag) + "_" + stamp);

    if R.kLast == 0
        fprintf("  no command was sent in this run, nothing to plot\n");
        return;
    end

    % commanded samples only
    idx = 1:R.kLast;
    t = R.t(idx); dt = R.dt(idx); e = R.e(:,idx); tau = R.tau(:,idx);
    q = R.q(:,idx); qdot_hat = R.qdot_hat(:,idx); tau_meas = R.tau_meas(:,idx);

    rmse = sqrt(mean(e.^2,2));
    fprintf("  %d samples, t = %.2f s\n",numel(t),t(end));
    fprintf("  joint      RMSE [rad]   final e [rad]\n");
    for i = 1:4
        fprintf("    %d      %9.4f     %+9.4f\n",i,rmse(i),e(i,end));
    end
    fprintf("  dt mean = %.4f s, max = %.4f s\n",mean(dt),max(dt));

    figDir = fullfile(codeDir,'..','..','report','figures','task2_robot',tag);
    if ~exist(figDir,'dir'), mkdir(figDir); end
    base = "task2_robot_" + tag + "_" + stamp;

    figs = {};
    names = strings(0);

    figs{end+1} = joint_plot(t,q,R.q_d,'$q$ [rad]','Task 2 robot: joint positions'); names(end+1) = "q";
    figs{end+1} = joint_plot(t,qdot_hat,[],'$\dot{q}$ [rad/s]','Task 2 robot: joint velocities'); names(end+1) = "qdot";
    figs{end+1} = joint_plot(t,e,[],'$e$ [rad]','Task 2 robot: tracking error'); names(end+1) = "e";
    figs{end+1} = joint_plot(t,tau,[],'$\tau$ [N m]','Task 2 robot: torques',tau_meas); names(end+1) = "tau";

    % sliding variable ||z|| against the boundary layer, if the run logged z
    if isfield(R,'z')
        z = R.z(:,idx);
        f = figure('Name','Task 2 robot: sliding variable','Units','inches','Position',[1 1 7 3],'Visible','off');
        theme(f,'light');
        semilogy(t,vecnorm(z),'LineWidth',1.2); hold on;
        if isfield(R,'epsilon')
            yline(R.epsilon,'--','$\varepsilon$','Interpreter','latex');
        end
        grid on; set(gca,'TickLabelInterpreter','latex');
        xlabel('$t$ [s]','Interpreter','latex'); ylabel('$\|z\|$','Interpreter','latex');
        title('Task 2 robot: sliding variable $z = D^\top Q \xi$','Interpreter','latex');
        figs{end+1} = f; names(end+1) = "z";
    end

    f = figure('Name','Task 2 robot: sample time','Units','inches','Position',[1 1 7 3],'Visible','off');
    theme(f,'light');
    plot(t,1e3*dt,'LineWidth',1.2); yline(1e3*R.t_sample,'--');
    grid on; set(gca,'TickLabelInterpreter','latex');
    xlabel('$t$ [s]','Interpreter','latex'); ylabel('$\Delta t$ [ms]','Interpreter','latex');
    title('Task 2 robot: achieved sample time','Interpreter','latex');
    figs{end+1} = f; names(end+1) = "dt";

    for i = 1:numel(figs)
        exportgraphics(figs{i},fullfile(figDir,base + "_" + names(i) + ".png"),'Resolution',300);
        figs{i}.Visible = "on";
    end
    fprintf("  figures saved to %s\n",figDir);
end

function fig = joint_plot(t,y,yd,ylab,ttl,ymeas)
    % one tile per joint: measured, optional desired constant and torque from the measured current
    fig = figure('Name',ttl,'Units','inches','Position',[1 1 7 4.5],'Visible','off');
    theme(fig,'light');
    tl = tiledlayout(fig,2,2);
    for i = 1:4
        nexttile(tl);
        leg = {'measured'};
        if nargin >= 6
            plot(t,ymeas(i,:),'Color',[0.6 0.6 0.6],'LineWidth',1.0); hold on;
            leg = {'measured (from current)','commanded'};
        end
        plot(t,y(i,:),'LineWidth',1.2); hold on;
        if ~isempty(yd)
            yline(yd(i),':','LineWidth',1.2); leg{end+1} = 'desired';
        end
        grid on;
        set(gca,'TickLabelInterpreter','latex');
        xlabel('$t$ [s]','Interpreter','latex');
        ylabel(ylab,'Interpreter','latex');
        title("Joint " + i,'Interpreter','latex');
        if i == 1
            legend(leg,'Location','best','Interpreter','latex');
        end
    end
    title(tl,ttl,'Interpreter','latex');
end
