% Scenario A on the robot, saved by bonus_3_robot.m (spec 6.5, On the Robot):
% measured deviation p~_z against the prediction K^-1 f^_z from the estimated force
% plot_bonus_3_robot(fname): fname is the run's .mat file; with no argument, the newest run in data/

function plot_bonus_3_robot(fname)

    codeDir = fileparts(mfilename('fullpath'));
    addpath(fullfile(codeDir,'generated_dynamics'));
    dataDir = fullfile(codeDir,'..','data');

    if nargin < 1 || isempty(fname)
        runs = dir(fullfile(dataDir,'robot_bonus3_*.mat'));
        if isempty(runs), error("No robot_bonus3_*.mat file in %s",dataDir); end
        [~,iNew] = max([runs.datenum]);
        fname = fullfile(runs(iNew).folder,runs(iNew).name);
    end
    R = load(fname);
    fprintf("Plotting %s\n",fname);

    % run name and time stamp from the file name: robot_bonus3_<tag>_<stopFlag>_<stamp>.mat
    [~,name] = fileparts(fname);
    name = string(name);
    stamp = extractAfter(name,strlength(name) - 15);
    tag = extractBetween(name,"robot_bonus3_","_" + string(R.stopFlag) + "_" + stamp);

    if R.kLast == 0
        fprintf("  no command was sent in this run, nothing to plot\n");
        return;
    end

    % commanded samples only
    idx = 1:R.kLast;
    t = R.t(idx); q = R.q(:,idx); ex = R.ex(:,idx); tau_meas = R.tau_meas(:,idx);
    ptil = R.ptil(:,idx);
    p = R.p; K = R.K;
    N = numel(t);

    % force estimate: spec formula J^-T (G - tau^), and with the commanded Coulomb term added back
    % (tau_c cancels joint friction, it is not part of the hand force)
    f_spec = zeros(4,N);
    f_hat = zeros(4,N);
    for k = 1:N
        J = analytic_jacobian(q(:,k),p);
        G = G_fun(q(:,k),p);
        tau_c = zeros(4,1);
        if R.comp_coul
            tau_c = R.Fc_hat.*tanh(J'*K*ex(:,k)/R.tau0);
        end
        f_spec(:,k) = J'\(G - tau_meas(:,k));
        f_hat(:,k) = J'\(G + tau_c - tau_meas(:,k));
    end

    % remove the rest values (free hold before the pushes)
    inBase = t >= R.win_base(1) & t < R.win_base(2);
    dp = ptil - mean(ptil(:,inBase),2);
    df_spec = f_spec - mean(f_spec(:,inBase),2);
    df_hat = f_hat - mean(f_hat(:,inBase),2);

    Kp = K(1:3,1:3);
    p_pred = Kp\df_hat(1:3,:);
    p_pred_spec = Kp\df_spec(1:3,:);

    % quasi-static push samples: |p~_z| > 4 mm and end-effector speed below 0.01 m/s
    v = [0, vecnorm(diff(ptil,1,2))./diff(t)];
    qs = t >= R.phase_t(2) & abs(dp(3,:)) > 0.004 & v < 0.01;
    fprintf("  rest p~ (%g-%g s) = [%s] mm\n",R.win_base,num2str(1e3*mean(ptil(:,inBase),2)','%.2f '));
    if nnz(qs) > 5
        c = polyfit(dp(3,qs),df_hat(3,qs),1);
        fprintf("  quasi-static samples: %d, max |p~_z| = %.1f mm\n",nnz(qs),1e3*max(abs(dp(3,qs))));
        fprintf("  fitted stiffness f^_z / p~_z = %.1f N/m (K = %g N/m)\n",c(1),K(3,3));
        fprintf("  RMS(p~_z - K^-1 f^_z) = %.2f mm (spec formula only: %.2f mm)\n", ...
            1e3*sqrt(mean((dp(3,qs) - p_pred(3,qs)).^2)),1e3*sqrt(mean((dp(3,qs) - p_pred_spec(3,qs)).^2)));
    end

    figDir = fullfile(codeDir,'..','..','report','figures','bonus3_robot',tag);
    if ~exist(figDir,'dir'), mkdir(figDir); end
    base = "bonus3_robot_" + tag + "_" + stamp;

    f1 = figure('Name','Bonus 3 robot: deviation and prediction','Units','inches','Position',[1 1 7 5],'Visible','off');
    theme(f1,'light');
    tl = tiledlayout(f1,2,1);

    nexttile(tl);
    plot(t,1e3*dp(3,:),'LineWidth',1.2); hold on;
    plot(t,1e3*p_pred(3,:),'--','LineWidth',1.2);
    plot(t,1e3*p_pred_spec(3,:),':','LineWidth',1.0);
    xline(R.phase_t(2:end),':','Color',[0.4 0.4 0.4]);
    xlim([0 t(end)]);
    grid on; set(gca,'TickLabelInterpreter','latex');
    ylabel('$\tilde p_z$ [mm]','Interpreter','latex');
    legend('measured $\tilde p_z$','$K^{-1}\hat f_z$','$K^{-1}\hat f_z$, no Coulomb term','Location','south','Orientation','horizontal','Interpreter','latex');

    nexttile(tl);
    plot(t,df_hat(3,:),'LineWidth',1.2); hold on;
    plot(t,df_spec(3,:),':','LineWidth',1.0);
    xline(R.phase_t(2:end),':','Color',[0.4 0.4 0.4]);
    xlim([0 t(end)]);
    grid on; set(gca,'TickLabelInterpreter','latex');
    ylabel('$\hat f_z$ [N]','Interpreter','latex');
    legend('with Coulomb term','spec formula','Location','best','Interpreter','latex');

    xlabel(tl,'$t$ [s]','Interpreter','latex');
    title(tl,'Bonus 3 robot, Scenario A: deviation and prediction from the estimated force','Interpreter','latex');

    exportgraphics(f1,fullfile(figDir,base + "_pred.png"),'Resolution',300);
    f1.Visible = "on";
    fprintf("  figure saved to %s\n",figDir);
end
