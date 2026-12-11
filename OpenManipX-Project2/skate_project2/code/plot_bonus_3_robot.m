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

    % quasi-static samples per axis: |p~_i| > 4 mm and end-effector speed below 0.01 m/s
    v = [0, vecnorm(diff(ptil,1,2))./diff(t)];
    axs = ["x","y","z"];
    fprintf("  rest p~ (%g-%g s) = [%s] mm\n",R.win_base,num2str(1e3*mean(ptil(:,inBase),2)','%.2f '));
    for i = 1:3
        qs = t >= R.phase_t(2) & abs(dp(i,:)) > 0.004 & v < 0.01;
        if nnz(qs) > 5
            c = polyfit(dp(i,qs),df_hat(i,qs),1);
            fprintf("  %s: quasi-static samples %d, max |p~| = %.1f mm, fitted stiffness %.1f N/m (K = %g), RMS(p~ - K^-1 f^) = %.2f mm (spec formula only: %.2f mm)\n", ...
                axs(i),nnz(qs),1e3*max(abs(dp(i,qs))),c(1),K(i,i), ...
                1e3*sqrt(mean((dp(i,qs) - p_pred(i,qs)).^2)),1e3*sqrt(mean((dp(i,qs) - p_pred_spec(i,qs)).^2)));
        end
    end

    % hold windows from the data: stretches after the first push prompt with |p~| > 4 mm lasting at least 1 s,
    % trimmed by 0.4 s at the start and 0.3 s at the end to drop the push and release ramps
    m = t >= R.phase_t(2) & vecnorm(dp) > 0.004;
    dm = diff([0, double(m), 0]);
    iS = find(dm == 1); iE = find(dm == -1) - 1;
    nPush = 0;
    for j = 1:numel(iS)
        if t(iE(j)) - t(iS(j)) < 1.0, continue; end
        w = t >= t(iS(j)) + 0.4 & t <= t(iE(j)) - 0.3;
        nPush = nPush + 1;
        pm = mean(dp(:,w),2); fm = mean(df_hat(1:3,w),2); fs = mean(df_spec(1:3,w),2);
        [~,ia] = max(abs(pm));
        fprintf("  push %d (%.2f-%.2f s), mainly along %s: p~ = [%s] mm, K^-1 f^ = [%s] mm (spec only [%s] mm), f^_%s/p~_%s = %.1f N/m, |f^|/|p~| = %.1f N/m\n", ...
            nPush,t(iS(j)),t(iE(j)),axs(ia),num2str(1e3*pm','%.1f '),num2str(1e3*(Kp\fm)','%.1f '),num2str(1e3*(Kp\fs)','%.1f '), ...
            axs(ia),axs(ia),fm(ia)/pm(ia),norm(fm)/norm(pm));
    end

    figDir = fullfile(codeDir,'..','..','report','figures','bonus3_robot',tag);
    if ~exist(figDir,'dir'), mkdir(figDir); end
    base = "bonus3_robot_" + tag + "_" + stamp;

    f1 = figure('Name','Bonus 3 robot: deviation and prediction','Units','inches','Position',[1 1 7 8],'Visible','off');
    theme(f1,'light');
    tl = tiledlayout(f1,4,1);

    for i = 1:3
        nexttile(tl);
        plot(t,1e3*dp(i,:),'LineWidth',1.2); hold on;
        plot(t,1e3*p_pred(i,:),'--','LineWidth',1.2);
        plot(t,1e3*p_pred_spec(i,:),':','LineWidth',1.0);
        xline(R.phase_t(2:end),':','Color',[0.4 0.4 0.4]);
        xlim([0 t(end)]);
        grid on; set(gca,'TickLabelInterpreter','latex');
        ylabel("$\tilde p_" + axs(i) + "$ [mm]",'Interpreter','latex');
        if i == 1
            legend('measured $\tilde p$','$K^{-1}\hat f$','$K^{-1}\hat f$, no Coulomb term','Location','northoutside','Orientation','horizontal','Interpreter','latex');
        end
    end

    nexttile(tl);
    plot(t,df_hat(1:3,:),'LineWidth',1.2); hold on;
    xline(R.phase_t(2:end),':','Color',[0.4 0.4 0.4]);
    xlim([0 t(end)]);
    grid on; set(gca,'TickLabelInterpreter','latex');
    ylabel('$\hat f$ [N]','Interpreter','latex');
    legend('$\hat f_x$','$\hat f_y$','$\hat f_z$','Location','best','Orientation','horizontal','Interpreter','latex');

    xlabel(tl,'$t$ [s]','Interpreter','latex');
    title(tl,'Bonus 3 robot, Scenario A: deviation and prediction from the estimated force','Interpreter','latex');

    exportgraphics(f1,fullfile(figDir,base + "_pred.png"),'Resolution',300);
    f1.Visible = "on";

    % measured deviation p~(t) per axis (rest value removed)
    f2 = figure('Name','Bonus 3 robot: deviation','Units','inches','Position',[1 1 7 6],'Visible','off');
    theme(f2,'light');
    tl2 = tiledlayout(f2,3,1);
    for i = 1:3
        nexttile(tl2);
        plot(t,1e3*dp(i,:),'LineWidth',1.2); hold on;
        xline(R.phase_t(2:end),':','Color',[0.4 0.4 0.4]);
        xlim([0 t(end)]);
        grid on; set(gca,'TickLabelInterpreter','latex');
        ylabel("$\tilde p_" + axs(i) + "$ [mm]",'Interpreter','latex');
    end
    xlabel(tl2,'$t$ [s]','Interpreter','latex');
    title(tl2,'Bonus 3 robot: deviation under hand pushes (baseline removed)','Interpreter','latex');
    exportgraphics(f2,fullfile(figDir,base + "_ptil.png"),'Resolution',300);
    f2.Visible = "on";
    fprintf("  figure saved to %s\n",figDir);
end
