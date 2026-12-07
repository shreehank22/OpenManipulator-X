% Task 1 on the robot: computed torque control (spec 4.6, 4.7)
% same inverse_controller.m as in simulation, fed with the measured q and the position-difference velocity

function problem_1_robot()

    codeDir = fileparts(mfilename('fullpath'));
    addpath(fullfile(codeDir,'Communication_Code'));
    addpath(fullfile(codeDir,'generated_dynamics'));
    run(fullfile(codeDir,'init_libraries.m'));
    dataDir = fullfile(codeDir,'..','data');

    % model and task (same as problem_1.m)

    [p,pf] = load_model();
    q_d = [0.50;-0.35;0.30;0.15];
    qdot_d = [0;0;0;0];
    qddot_d = [0;0;0;0];
    q_start = [0.1;0.1;0.1;0];   % spec 4.6 initial configuration

    % joint-level stiffness K [N m/rad], decoupled through the inertia: Kp = M_hat(q_d)^-1*K, so the
    % PD torque M_hat*Kp*e ~ K*e gives each motor its own push. With a diagonal Kp the errors of
    % joints 2 and 3 cancelled each other through M23 and both stalled on stiction (~0.17, >0.12 N m).
    % K_i ~ stiction_i / target error. Kd stays diagonal: M_hat^-1*D would need ~500 rad/s along
    % M_hat's weak (joint 3-4) direction and is unstable at Ts = 0.01.
    % joint 1: M_hat_11*Kd above ~0.06 N m s/rad oscillates at 7.7 Hz (lagged velocity), so Kd1 = 4
    % K3, K4 raised to stiction/target error (~0.13/0.03, ~0.05/0.035) after K = [0.45 2.5 2 0.5] left e3, e4 = 0.07, 0.11
    % Kp below 80 on every joint: the friction compensation Fc_hat now carries the static push, so the
    % stiffness no longer has to beat stiction (run 205114 used Kp = [25 100 300 50], Kd = [4 10 10 25]).
    % Kd for zeta = Kd/(2 sqrt(Kp)) = [0.60 0.71 0.71 0.79]: the position-difference velocity (lag ~16 ms
    % instead of 50 ms) moves the 7-8 Hz buzz limit up, so Kd1 = 6 (was capped at 4)
    % (Kp = 79, Kd = [9 14 11 11] for lowest RMSE, run 211828: robust then equals CTC inside the layer)
    Kp = diag([25;60;60;40]);
    % Kd2 = Kd3 = 18 made joints 2, 3 oscillate at 7.9 Hz once they moved freely (with the 50 ms velocity reading)
    Kd = diag([6;11;11;10]);
    tau_max = 1.5;                 % torque saturation [N m] (spec 4.5), about 1.7 A, below the 4.1 N m stall

    % viscous friction compensation off on the robot: the identified fv (0.37, 0.14 on joints 2, 3)
    % exceeds the controller damping M_ii*Kd, so compensating it made joint 3 run away
    pf_ctrl = zeros(4,1);

    % Coulomb friction model added to the computed torque (same as problem_2_robot.m).
    % Fc fitted to the sysID residual tau - (M qdd + C qd + G) with Fc*tanh(qd/0.02): [0.03 0.18 0.14 0.04]
    % (with Coulomb in, the fitted viscous fv2, fv3 drop to ~0: the identified fv was mostly Coulomb);
    % joint 1 uses its rest stiction 0.01. Direction from the error only, tanh(e/e0): pushes toward the
    % set point, also from standstill. With qdot in the direction (run 190502) the compensation cancelled
    % the friction during the motion and joints 2, 3 hunted at ~2 Hz, +-0.1 rad.
    % Fc4 = 0.08: joint 4 stuck at e4 = 0.16 with 0.04 (G4 ~0.03 N m too large in the model + stiction 0.05)
    Fc_hat = [0.01;0.17;0.13;0.08];   % [N m]; Fc3 = 0.15 (runs 210249-210853) made j3 overshoot further and stick at 13-15 mrad on the rebound
    e0 = 0.01;                        % [rad] tanh width (0.02 left e3, e4 = 0.009, 0.010 in run 190838)
    use_Fc = true;                    % Coulomb compensation on (false: CTC vs robust under the friction model error, runs 203443, 203522)

    t_sample = 0.01;             % same Ts as the identification run in use; needs the USB latency_timer at 1 ms (spec 4.6 item 2)
    % velocity from position differences: the getJointsReadings velocity lags dq/dt by ~5 samples (50 ms,
    % run 204211), which caused the 7-8 Hz buzz that capped Kd. Backward difference over the measured
    % interval, then a first-order low-pass (fc = 20 Hz) against the 0.0015 rad position steps
    f_v = 10;                    % [Hz] velocity filter cutoff (20 Hz: +-0.05 N m torque ripple from encoder-count dither, run 205206)
    a_v = exp(-2*pi*f_v*t_sample);
    T_f = 10;
    N = round(T_f/t_sample);

    % safety box (joint limits from Phase 2) and error limit

    q_min = [-1.5;-1.5;-1.5;-1.7];
    q_max = [1.5;1.5;1.4;1.97];
    margin = deg2rad(10);
    e_max = 1.0;                 % [rad]

    % unit factors at the interface (spec 4.3)

    deg2rad_f = pi/180;
    mA2A = 1/1000;
    A2mA = 1000;

    % logs (spec 4.6 item 3)

    t = zeros(1,N);
    dt = zeros(1,N);
    q = zeros(4,N+1);
    qdot = zeros(4,N+1);
    qdot_hat = zeros(4,N+1);     % position-difference velocity used by the controller [rad/s]
    current = zeros(4,N+1);      % measured [A]
    tau = zeros(4,N);            % commanded [N m]
    e = zeros(4,N);
    raw = zeros(3,4,N);          % raw getJointsReadings (deg, deg/s, mA)
    cmd_mA = zeros(4,N);         % current command sent [mA]
    kLast = 0;                   % last sample with a command sent
    kRead = 0;                   % last sample with a reading (includes the stop sample)
    stopFlag = "complete";
    runError = [];
    errMsg = "";

    % run name and console log (everything printed in this run goes to a .log file)
    if use_Fc, fcTag = "_Fc" + strjoin(string(Fc_hat'),"-"); else, fcTag = "_noFc"; end
    tag = "Kp" + strjoin(string(diag(Kp)'),"-") + "_Kd" + strjoin(string(diag(Kd)'),"-") + fcTag + "_Ts" + t_sample + "_vdiff";
    stamp = string(datetime("now","Format","yyyyMMdd_HHmmss"));
    if ~exist(dataDir,'dir'), mkdir(dataDir); end
    logFile = fullfile(dataDir,"robot_task1_" + tag + "_" + stamp + ".log");
    diary(char(logFile));
    fprintf("Run %s, Kp = [%s], Kd = [%s], Ts = %g, tau_max = %g, friction comp = [%s]\n",stamp,num2str(diag(Kp)'),num2str(diag(Kd)'),t_sample,tau_max,num2str(pf_ctrl','%.3f '));

    robot = Robot();
    stopGuard = onCleanup(@() stop_robot(robot));

    try
        % move to q(0) with position control (spec 4.6)
        input("SUPPORT THE ARM, then press Enter to move to q(0) (position mode)... ","s");
        robot.writeMode('p');
        robot.writeTime(3);
        robot.writeMotorState(true);
        robot.writeJoints((q_start/deg2rad_f)');
        pause(4);

        % switch to current control (torque drops during the switch)
        input("SUPPORT THE ARM, then press Enter to switch to current mode and start... ","s");
        robot.writeMode('c');

        % control loop: read, control, send, then wait; the reading is inside the timed
        % sample so dt is the true sample period (spec 4.6 item 2)
        t0 = tic;
        for k = 1:N
            tLoop = tic;
            t(k) = toc(t0);
            if t(k) >= T_f, break; end   % end on time, in case the loop is slower than t_sample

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
                % measured initial configuration (report it, spec 4.6)
                q_0 = q(:,1);
                fprintf("Measured q(0) = [%s] deg\n",num2str(q_0'/deg2rad_f,'%.2f '));
            end

            % safety: joint limits, large error, bad readings
            if any(q(:,k) < q_min + margin) || any(q(:,k) > q_max - margin)
                stopFlag = "limit"; warning("Joint limit at t = %.2f s, stopping.",t(k)); break;
            end
            e(:,k) = q_d - q(:,k);
            if any(abs(e(:,k)) > e_max) || any(~isfinite(q(:,k)))
                stopFlag = "error_limit"; warning("Error too large at t = %.2f s, stopping.",t(k)); break;
            end

            % computed torque on the measured state (spec 4.6 item 1)
            tau(:,k) = inverse_controller(q(:,k),qdot_hat(:,k),q_d,qdot_d,qddot_d,Kp,Kd,p,pf_ctrl);
            tau(:,k) = tau(:,k) + use_Fc*Fc_hat.*tanh(e(:,k)/e0);   % Coulomb compensation
            tau(:,k) = min(max(tau(:,k),-tau_max),tau_max);   % saturation required by spec 4.5

            % torque -> current [A] -> [mA]
            cmd_mA(:,k) = torque_to_current(tau(:,k))*A2mA;
            robot.writeCurrents(cmd_mA(:,k)');
            kLast = k;

            % fixed sample time (spec 4.6 item 2)
            while toc(tLoop) < t_sample
            end
            dt(k) = toc(tLoop);
        end

        % end of the loop: joint 1 carries no gravity, so any leftover torque would spin the base.
        % Zero joint 1 and hold joints 2-4 with model gravity at the last valid reading until position mode.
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

        % hold the arm right away at the end of the run (t = T_f or a safety stop): position mode
        % at the present position, no waiting in current mode
        fprintf("Run ended (%s): holding the present position in position mode\n",stopFlag);
        clear stopGuard   % runs stop_robot now
    catch runError
        stopFlag = "error";
        errMsg = string(runError.message);
        fprintf("Run error: %s\n",errMsg);
    end

    clear stopGuard   % after an error: runs stop_robot (does nothing if already run above)

    % save every run, whatever happened (spec 4.6 item 3)
    % samples 1:kRead were read (the last one may be the stop sample, with no command sent)

    idx = 1:kRead;
    t = t(idx); dt = dt(idx); e = e(:,idx); tau = tau(:,idx); cmd_mA = cmd_mA(:,idx);
    q = q(:,idx); qdot = qdot(:,idx); qdot_hat = qdot_hat(:,idx); current = current(:,idx); raw = raw(:,:,idx);
    tau_meas = current_to_torque(current);      % torque from the measured current (spec 4.7 item 4)
    if ~exist('q_0','var'), q_0 = []; end

    fname = fullfile(dataDir,"robot_task1_" + tag + "_" + stopFlag + "_" + stamp + ".mat");
    save(fname,'t','dt','q','qdot','qdot_hat','f_v','current','tau','tau_meas','cmd_mA','raw','e','q_0','q_d', ...
        'Kp','Kd','t_sample','T_f','tau_max','q_min','q_max','margin','e_max','p','pf','pf_ctrl','Fc_hat','e0','use_Fc', ...
        'stopFlag','errMsg','kLast','kRead');
    fprintf("Stopped (%s). Saved %d samples (%d commanded) to %s\n",stopFlag,kRead,kLast,fname);

    if kLast == 0
        diary off;
        if ~isempty(runError), rethrow(runError); end
        return;
    end
    idx = 1:kLast;
    t = t(idx); dt = dt(idx); e = e(:,idx); tau = tau(:,idx);
    q = q(:,idx); qdot = qdot(:,idx); qdot_hat = qdot_hat(:,idx); tau_meas = tau_meas(:,idx);

    rmse = sqrt(mean(e.^2,2));
    fprintf("  final e = [%s] rad,  RMSE = [%s] rad\n",num2str(e(:,end)','%.4f '),num2str(rmse','%.4f '));
    fprintf("  dt mean = %.4f s, max = %.4f s\n",mean(dt),max(dt));

    % plots: measured vs desired only (no sim overlay)

    S.t = []; sim = {[],[],[],[]};

    figDir = fullfile(codeDir,'..','..','report','figures','task1_robot',tag);
    if ~exist(figDir,'dir'), mkdir(figDir); end
    base = "task1_robot_" + tag + "_" + stamp;

    f1 = overlay(t,q,S.t,sim{1},q_d,'$q$ [rad]','Task 1 robot: joint positions');
    f2 = overlay(t,qdot_hat,S.t,sim{2},[],'$\dot{q}$ [rad/s]','Task 1 robot: joint velocities');
    f3 = overlay(t,e,S.t,sim{3},[],'$e$ [rad]','Task 1 robot: tracking error');
    f4 = overlay(t,tau,S.t,sim{4},[],'$\tau$ [N m]','Task 1 robot: torques',tau_meas);
    f5 = figure('Name','Task 1 robot: sample time','Units','inches','Position',[1 1 7 3],'Visible','off');
    theme(f5,'light');
    plot(t,1e3*dt,'LineWidth',1.2); yline(1e3*t_sample,'--');
    grid on; set(gca,'TickLabelInterpreter','latex');
    xlabel('$t$ [s]','Interpreter','latex'); ylabel('$\Delta t$ [ms]','Interpreter','latex');
    title('Task 1 robot: achieved sample time','Interpreter','latex');

    figs = {f1,f2,f3,f4,f5};
    names = ["q","qdot","e","tau","dt"];
    for i = 1:numel(figs)
        exportgraphics(figs{i},fullfile(figDir,base + "_" + names(i) + ".png"),'Resolution',300);
        figs{i}.Visible = "on";
    end
    fprintf("  figures saved to %s\n",figDir);
    fprintf("  console log saved to %s\n",logFile);
    diary off;

    if ~isempty(runError), rethrow(runError); end
end

function fig = overlay(t,y,ts,ys,yd,ylab,ttl,ymeas)
    % robot (solid) vs sim (dashed), optional constant reference and measured torque
    fig = figure('Name',ttl,'Units','inches','Position',[1 1 7 4.5],'Visible','off');
    theme(fig,'light');
    tl = tiledlayout(fig,2,2);
    for i = 1:4
        nexttile(tl);
        leg = {'measured'};
        if nargin >= 8
            plot(t,ymeas(i,:),'Color',[0.6 0.6 0.6],'LineWidth',1.0); hold on;
            leg = {'measured (from current)','commanded'};
        end
        plot(t,y(i,:),'LineWidth',1.2); hold on;
        if ~isempty(ys)
            plot(ts,ys(i,:),'--','LineWidth',1.2); leg{end+1} = 'sim';
        end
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
