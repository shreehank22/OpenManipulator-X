% Bonus 3 on the robot: impedance control holding xd of Scenario A (spec 6.5, On the Robot)

function bonus_3_robot()

    codeDir = fileparts(mfilename('fullpath'));
    addpath(fullfile(codeDir,'Communication_Code'));
    addpath(fullfile(codeDir,'generated_dynamics'));
    init_libs(codeDir);   % init_libraries.m creates a variable: run it outside this (nested-function) workspace
    dataDir = fullfile(codeDir,'..','data');

    % model and hold point (Scenario A of bonus_3.m: xd = x(q_d), held constant)

    [p,pf] = load_model();
    q_hold = [0.50;-0.35;0.30;0.15];                    % q_d of Tasks 1 and 2 (Scenario A starts at q(0) = q_d)
    x_hold = [FK_fun(q_hold,p); sum(q_hold(2:4))];      % [p; phi] = [0.2120 0.1093 0.1816 0.1000]
    xd_dot = zeros(4,1);
    xd_ddot = zeros(4,1);

    % impedance gains (spec 6.5): first three entries act on p [N/m, N s/m], last on phi [N m/rad, N m s/rad]

    K = diag([100;100;100;1]);   % spec gains
    D = diag([2;2;2;0.01]);

    % viscous friction left uncompensated: compensating the identified fv made joint 3 run away on the robot.
    comp_fric = false;

    % Coulomb compensation along the spring torque tau_s = J'*K*e: Fc_hat.*tanh(tau_s/tau0).
    % Without it the joints stick within ~7 mm of xd (1 cm in z gives ~0.23 N m at joints 2-3, Fc2 = 0.17).
    % It only cancels friction in the direction the spring pulls and vanishes at xd, so K is unchanged
    % for |tau_s| >> tau0. Fc_hat as in problem_1_robot.m.
    comp_coul = false;
    Fc_hat = [0.01;0.17;0.13;0.08];   % [N m]
    tau0 = 0.3;                       % [N m] smoothing; 0.05 made the slope Fc/tau0 (x3.4 stiffness at joint 2) shake the arm at 6.7 Hz
    tau_max = 1.5;               % torque saturation [N m] (spec 4.5), as in problem_1_robot.m

    % timing and velocity filter (same as problem_1_robot.m); needs the USB latency_timer at 1 ms

    t_sample = 0.01;
    Ts_robot = 0.0101;           % [s] achieved sample time (mean dt of the previous bonus 3 robot runs)
    T_max = 600;                 % [s] upper limit only: the run continues until STOP
    N = round(T_max/t_sample);
    f_v = Inf;                   % [Hz] velocity filter cutoff (Inf: no filter, raw position difference)
    a_v = exp(-2*pi*f_v*t_sample);

    % known force: a mass hung from the gripper at the tool point gives f = [0; 0; -m g] and no moment on phi,
    % so the predicted deviation is p~ = K^-1 f, i.e. p~z = -m g/Kz (x and y stay at zero)
    m_hang = 0;                  % [kg] hung mass, weighed (or from a known label) before the run; 0: no mass, pushes only
    g0 = 9.81;
    ptil_pred = K(1:3,1:3)\[0;0;-m_hang*g0];

    % protocol (timed, with a beep at each change): baseline, hang the mass, remove it, push by hand until STOP
    phase_t = [0 5 25 40];
    phase_msg = ["free (do not touch)", ...
        "HANG the mass gently from the gripper, let go, hands off", ...
        "REMOVE the mass gently, hands off", ...
        "PUSH gently by hand (x, y, z down), 2-3 cm, hold 2 s, then let go at once (free return). Click STOP to end"];
    win_base = [1 5];            % baseline window [s] (removes the model's gravity offset in p~)
    win_mass = [15 25];          % mass hanging and settled [s]
    win_after = [35 40];         % mass removed and settled [s]
    if m_hang == 0               % pushes only: baseline, then push by hand from 5 s
        phase_t = [0 5];
        phase_msg = phase_msg([1 4]);
        win_mass = [];
        win_after = [];
    end

    % safety box (joint limits from Phase 2) and workspace limit on the deviation

    q_min = [-1.5;-1.5;-1.5;-1.7];
    q_max = [1.5;1.5;1.4;1.97];
    margin = deg2rad(10);
    ptil_max = 0.06;             % [m] stop if the end effector is dragged further than this from xd
    q_ref = q_hold;              % [rad] known reference pose the arm is sent to at the end of every run

    % unit factors at the interface (spec 4.3)

    deg2rad_f = pi/180;
    mA2A = 1/1000;
    A2mA = 1000;

    % logs

    t = zeros(1,N);
    dt = zeros(1,N);
    q = zeros(4,N+1);
    qdot = zeros(4,N+1);
    qdot_hat = zeros(4,N+1);     % position-difference velocity used by the controller [rad/s]
    current = zeros(4,N+1);      % measured [A]
    tau = zeros(4,N);            % commanded [N m]
    x = zeros(4,N);              % [p; phi] from the measured q
    ex = zeros(4,N);             % xd - x
    raw = zeros(3,4,N);          % raw getJointsReadings (deg, deg/s, mA)
    cmd_mA = zeros(4,N);         % current command sent [mA]
    kLast = 0;                   % last sample with a command sent
    kRead = 0;                   % last sample with a reading (includes the stop sample)
    phase = 1;                   % next phase message index
    q_0 = [];
    hStop = [];                  % STOP window handle
    stopFlag = "ctrlc";          % changed by a safety stop, an error or T_max
    runError = [];
    errMsg = "";

    % run name and console log (everything printed in this run goes to a .log file)
    tag = "K" + strjoin(string(diag(K)'),"-") + "_D" + strjoin(string(diag(D)'),"-") + "_m" + round(1e3*m_hang) + "g" + ...
        "_Ts" + t_sample + "_vdiff_fv" + f_v + "_coul" + comp_coul;
    stamp = string(datetime("now","Format","yyyyMMdd_HHmmss"));
    if ~exist(dataDir,'dir'), mkdir(dataDir); end
    logFile = fullfile(dataDir,"robot_bonus3_" + tag + "_" + stamp + ".log");
    diary(char(logFile));
    fprintf("Run %s, K = [%s], D = [%s], mass %.3f kg then hand pushes until STOP, Ts = %g, tau_max = %g\n", ...
        stamp,num2str(diag(K)'),num2str(diag(D)'),m_hang,t_sample,tau_max);
    fprintf("Predicted deviation with the mass: p~ = [%s] mm\n",num2str(1e3*ptil_pred','%.1f '));

    % verify the gains in simulation at the achieved sample time first (spec 6.5, On the Robot):
    % Scenario A with the same controller settings, before the robot is touched
    [simOK,sim_ptil] = verify_gains_sim(K,D,Ts_robot,p,pf,q_hold,x_hold,comp_fric,tau_max);
    fprintf("Simulation check at Ts = %g s: stable = %d, p~ (5-6 s) = [%s] mm, predicted K^-1 f = [%s] mm\n", ...
        Ts_robot,simOK,num2str(1e3*sim_ptil','%.1f '),num2str(1e3*(K(1:3,1:3)\[0;0;-2])','%.1f '));
    if ~simOK
        diary off;
        error("The gains are not stable in simulation at Ts = %g s: change them before running the robot.",Ts_robot);
    end

    robot = Robot();
    % emergency stop on Ctrl+C or any exit: the anonymous function holds its own copy of robot, so it still
    % works after the workspace is gone (a nested function would not: its variables are destroyed first)
    guard = onCleanup(@() stop_robot(robot));

    try
        % move to the hold configuration with position control, so the run starts at xd
        input("SUPPORT THE ARM, then press Enter to move to the hold pose (position mode)... ","s");
        robot.writeMode('p');
        robot.writeTime(3);
        robot.writeMotorState(true);
        robot.writeJoints((q_hold/deg2rad_f)');
        pause(4);

        % STOP window: the button (or any key in the window, or closing it) ends the run with saving.
        % Made before the switch to current mode, since creating a figure takes a fraction of a second
        hStop = figure('Name','Bonus 3 robot: STOP','NumberTitle','off','MenuBar','none','ToolBar','none', ...
            'Units','pixels','Position',[100 100 320 140]);
        setappdata(hStop,'stop',false);
        uicontrol(hStop,'Style','pushbutton','String','STOP','FontSize',24,'Units','normalized', ...
            'Position',[0.05 0.1 0.9 0.8],'Callback',@(src,~) setappdata(ancestor(src,'figure'),'stop',true));
        hStop.KeyPressFcn = @(fig,~) setappdata(fig,'stop',true);
        hStop.CloseRequestFcn = @(fig,~) setappdata(fig,'stop',true);
        drawnow;

        % switch to current control (torque drops during the switch)
        input("SUPPORT THE ARM, then press Enter to switch to current mode and start (hands off until told)... ","s");
        robot.writeMode('c');

        % control loop: read, control, send, then wait; the reading is inside the timed sample
        t0 = tic;
        for k = 1:N
            tLoop = tic;
            t(k) = toc(t0);

            % protocol messages
            if phase <= numel(phase_t) && t(k) >= phase_t(phase)
                fprintf("t = %5.1f s: %s\n",t(k),phase_msg(phase));
                beep;
                phase = phase + 1;
            end

            % STOP button: callbacks are processed every 20 samples (0.2 s)
            if mod(k,20) == 0
                drawnow;
                if ~isvalid(hStop) || getappdata(hStop,'stop')
                    stopFlag = "stop"; break;
                end
            end

            r = robot.getJointsReadings();
            raw(:,:,k) = r;
            kRead = k;
            q(:,k) = r(1,:)'*deg2rad_f;
            qdot(:,k) = r(2,:)'*deg2rad_f;
            if k == 1
                qdot_hat(:,k) = qdot(:,k);
            else
                qdot_hat(:,k) = a_v*qdot_hat(:,k-1) + (1-a_v)*(q(:,k) - q(:,k-1))/(t(k) - t(k-1));
            end
            current(:,k) = r(3,:)'*mA2A;
            if k == 1
                q_0 = q(:,1);
                fprintf("Measured q(0) = [%s] deg\n",num2str(q_0'/deg2rad_f,'%.2f '));
            end

            % safety: joint limits, bad readings
            if any(q(:,k) < q_min + margin) || any(q(:,k) > q_max - margin) || any(~isfinite(q(:,k)))
                stopFlag = "limit"; warning("Joint limit at t = %.2f s, stopping.",t(k)); break;
            end

            % impedance control on the measured state (same controller as bonus_3.m)
            [tau(:,k),x(:,k),ex(:,k)] = impedance_controller(q(:,k),qdot_hat(:,k),x_hold,xd_dot,xd_ddot, ...
                K,D,p,pf,comp_fric);
            if comp_coul
                tau_s = analytic_jacobian(q(:,k),p)'*K*ex(:,k);
                tau(:,k) = tau(:,k) + Fc_hat.*tanh(tau_s/tau0);
            end

            % safety: end effector dragged too far from xd
            if norm(ex(1:3,k)) > ptil_max
                stopFlag = "ptil_limit"; warning("|p~| = %.1f mm at t = %.2f s, stopping.",1e3*norm(ex(1:3,k)),t(k)); break;
            end

            tau(:,k) = min(max(tau(:,k),-tau_max),tau_max);   % saturation required by spec 4.5

            % torque -> current [A] -> [mA]
            cmd_mA(:,k) = torque_to_current(tau(:,k))*A2mA;
            robot.writeCurrents(cmd_mA(:,k)');
            kLast = k;

            % fixed sample time
            while toc(tLoop) < t_sample
            end
            dt(k) = toc(tLoop);

            if k == N, stopFlag = "tmax"; end
        end
    catch runError
        stopFlag = "error";
        errMsg = string(runError.message);
        fprintf("Run error: %s\n",errMsg);
    end

    % normal end (STOP, safety stop, T_max or error): hold, stop, reference move, save and plot
    hold_currents();
    fprintf("Run ended (%s): holding the present position in position mode\n",stopFlag);
    clear guard   % runs stop_robot now
    finish_run();
    if ~isempty(runError), rethrow(runError); end

    function hold_currents()
        % joint 1 carries no gravity, so any leftover torque would spin the base:
        % zero joint 1 and hold joints 2-4 with model gravity at the last valid reading, until position mode
        try
            kValid = kRead;
            while kValid > 0 && ~(all(isfinite(q(:,kValid))) && all(q(:,kValid) > q_min) && all(q(:,kValid) < q_max))
                kValid = kValid - 1;   % a failed read returns -180 deg: use the last valid reading
            end
            if kValid > 0
                tau_end = G_fun(q(:,kValid),p);
                tau_end(1) = 0;
                tau_end = min(max(tau_end,-tau_max),tau_max);
            else
                tau_end = zeros(4,1);
            end
            robot.writeCurrents((torque_to_current(tau_end)*A2mA)');
        catch
            fprintf(2,"hold_currents: could not write the hold currents. SUPPORT THE ARM.\n");
        end
    end

    function finish_run()
        % reference move, save and plot (after stop_robot has put the arm in position mode)
        if ~isempty(hStop) && isvalid(hStop), delete(hStop); end

        % send the arm to the known reference pose with position control (3 s profile), if the bus answers
        try
            r = robot.getJointsReadings();
            if all(isfinite(r(1,:))) && all(abs(r(1,:)) < 170)
                fprintf("Moving to the reference pose q_ref = [%s] rad\n",num2str(q_ref','%.2f '));
                robot.writeTime(3);
                robot.writeJoints((q_ref/deg2rad_f)');
                pause(3.5);
            else
                fprintf(2,"finish_run: no valid reading, reference move skipped. SUPPORT THE ARM.\n");
            end
        catch
            fprintf(2,"finish_run: communication error, reference move skipped. SUPPORT THE ARM.\n");
        end

        % save every run, whatever happened

        idx = 1:kRead;
        t = t(idx); dt = dt(idx); tau = tau(:,idx); cmd_mA = cmd_mA(:,idx); x = x(:,idx); ex = ex(:,idx);
        q = q(:,idx); qdot = qdot(:,idx); qdot_hat = qdot_hat(:,idx); current = current(:,idx); raw = raw(:,:,idx);
        tau_meas = current_to_torque(current);      % torque from the measured current
        ptil = -ex(1:3,:);                          % deviation p~ = p - pd

        fname = fullfile(dataDir,"robot_bonus3_" + tag + "_" + stopFlag + "_" + stamp + ".mat");
        save(fname,'t','dt','q','qdot','qdot_hat','f_v','current','tau','tau_meas','cmd_mA','raw','x','ex','ptil', ...
            'q_0','q_hold','x_hold','K','D','phase_t','win_base','win_mass','win_after','m_hang','g0','ptil_pred', ...
            'q_ref','t_sample','T_max','tau_max','q_min','q_max','margin','ptil_max','p','pf','comp_fric', ...
            'comp_coul','Fc_hat','tau0','Ts_robot','simOK','sim_ptil', ...
            'stopFlag','errMsg','kLast','kRead');
        fprintf("Stopped (%s). Saved %d samples (%d commanded) to %s\n",stopFlag,kRead,kLast,fname);

        if kLast == 0
            diary off;
            return;
        end
        idx = 1:kLast;
        t = t(idx); dt = dt(idx); tau = tau(:,idx); ptil = ptil(:,idx);

        % deviation with the baseline removed (the baseline is the model's gravity offset at rest)

        inBase = t >= win_base(1) & t < win_base(2);
        if any(inBase)
            dp = ptil - mean(ptil(:,inBase),2);
        else
            dp = ptil;
        end
        fprintf("  p~ baseline (%g-%g s) = [%s] mm\n",win_base,num2str(1e3*mean(ptil(:,inBase),2)','%.2f '));
        inMass = false(size(t));
        inAfter = false(size(t));
        if m_hang > 0
            inMass = t >= win_mass(1) & t < win_mass(2);
            inAfter = t >= win_after(1) & t < win_after(2);
        end
        if any(inMass)
            fprintf("  mass (%g-%g s): p~ = [%s] mm, predicted [%s] mm\n",win_mass, ...
                num2str(1e3*mean(dp(:,inMass),2)','%.1f '),num2str(1e3*ptil_pred','%.1f '));
        end
        if any(inAfter)
            fprintf("  mass removed (%g-%g s): p~ = [%s] mm\n",win_after,num2str(1e3*mean(dp(:,inAfter),2)','%.1f '));
        end
        fprintf("  max |p~| during pushes (after %g s) = [%s] mm\n",phase_t(end),num2str(1e3*max(abs(dp(:,t >= phase_t(end))),[],2)','%.1f '));
        fprintf("  max |tau| = [%s] N m, dt mean = %.4f s, max = %.4f s\n",num2str(max(abs(tau),[],2)','%.3f '),mean(dt),max(dt));
        if mean(dt) > 1.1*t_sample
            fprintf(2,"  the loop did not keep up with Ts = %g s (mean dt %.4f s)\n",t_sample,mean(dt));
        end

        % plot: deviation p~(t) (spec 6.5, On the Robot)

        figDir = fullfile(codeDir,'..','..','report','figures','bonus3_robot',tag);
        if ~exist(figDir,'dir'), mkdir(figDir); end
        base = "bonus3_robot_" + tag + "_" + stamp;

        axs = ["x","y","z"];
        f1 = figure('Name','Bonus 3 robot: deviation','Units','inches','Position',[1 1 7 6],'Visible','off');
        theme(f1,'light');
        tl = tiledlayout(f1,3,1);
        for i = 1:3
            nexttile(tl);
            plot(t,1e3*dp(i,:),'LineWidth',1.2); hold on;
            if m_hang > 0
                plot(win_mass,1e3*ptil_pred(i)*[1 1],'--','LineWidth',1.2);   % prediction K^-1 f while the mass hangs
            end
            xline(phase_t(2:end),':','Color',[0.4 0.4 0.4]);
            grid on; set(gca,'TickLabelInterpreter','latex');
            ylabel("$\tilde p_" + axs(i) + "$ [mm]",'Interpreter','latex');
        end
        xlabel(tl,'$t$ [s]','Interpreter','latex');
        if m_hang > 0
            legend(nexttile(tl,3),{'measured','predicted $K^{-1}f$'},'Interpreter','latex','Location','best');
        end
        if m_hang > 0
            title(tl,sprintf('Bonus 3 robot: deviation, %.0f g mass then hand pushes (baseline removed)',1e3*m_hang),'Interpreter','latex');
        else
            title(tl,'Bonus 3 robot: deviation under hand pushes (baseline removed)','Interpreter','latex');
        end

        exportgraphics(f1,fullfile(figDir,base + "_ptil.png"),'Resolution',300);
        f1.Visible = "on";
        fprintf("  figure saved to %s\n",figDir);
        fprintf("  console log saved to %s\n",logFile);
        diary off;
    end
end

function [ok,ptil_ss] = verify_gains_sim(K,D,Ts,p,pf,q_d,x_d,comp_fric,tau_max)
    % Scenario A (spec 6.3) in simulation at the sample time Ts: start at q_d, hold x_d, push [0 0 -2] N for
    % 2 <= t < 6 s; torque held over each sample, ten RK4 substeps (spec 6.1), saturation as on the robot
    plant.p = p;
    plant.pf = pf;
    plant.M = @(q) M_fun(q,p);
    plant.fext = @(t,q) [0;0;-2]*(t >= 2 && t < 6);
    N = round(10/Ts);
    h = Ts/10;
    xs = [q_d;zeros(4,1)];
    pz = nan(3,N);
    tt = (0:N-1)*Ts;
    ok = true;
    for k = 1:N
        tau = impedance_controller(xs(1:4),xs(5:8),x_d,zeros(4,1),zeros(4,1),K,D,p,pf,comp_fric);
        tau = min(max(tau,-tau_max),tau_max);
        for j = 1:10
            xs = rk4_step(xs,tau,h,tt(k)+(j-1)*h,plant);
        end
        if any(~isfinite(xs))
            ok = false;
            break;
        end
        pz(:,k) = FK_fun(xs(1:4),p) - x_d(1:3);
    end
    ptil_ss = mean(pz(:,tt >= 5 & tt < 6),2);
    ok = ok && all(isfinite(ptil_ss)) && max(abs(pz(:,tt >= 9)),[],'all') < 1e-3;   % settled back at x_d
end

function init_libs(codeDir)
    % runs init_libraries.m in its own workspace; its addpath calls apply globally
    run(fullfile(codeDir,'init_libraries.m'));
end
