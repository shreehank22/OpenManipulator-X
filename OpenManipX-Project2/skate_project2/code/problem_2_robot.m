% This script executes robust dynamics-based control on the robot to reach a desired joint configuration. 

function problem_2_robot()

    % load the libraries and add the necessary paths.

    codeDir = fileparts(mfilename('fullpath'));
    addpath(fullfile(codeDir,'Communication_Code'));
    addpath(fullfile(codeDir,'generated_dynamics'));
    run(fullfile(codeDir,'init_libraries.m'));
    dataDir = fullfile(codeDir,'..','data');
    [p,pf] = load_model();

    % define the desired joint position, velocity and acceleration.

    q_d = [0.50;-0.35;0.30;0.15];
    qdot_d = [0;0;0;0];
    qddot_d = [0;0;0;0];
    q_start = [0.1;0.1;0.1;0];

    % Controller gains and maximum torque limit.

    zeta = [0.6;1.4;1.3;1];
    omega_n = [5;7.75;8.9;6.32];
    Kp = diag(round(omega_n.^2,1));
    tau_max = 1.5;

    % define the friction compensation and coulomb friction parameters.

    pf_scale = 0.5;
    pf_ctrl = pf_scale*pf;
    Kd = diag(round(2*zeta.*omega_n,1));

    Fc_hat = [0.03;0.17;0.16;0.08];
    e0 = 0.01;
    use_Fc = true;

    t_sample = 0.01;
    T_f = 10;
    N = round(T_f/t_sample);

    % define the robust control parameters

    H = [zeros(4) eye(4); -Kp -Kd];
    P = blkdiag(diag([0.02;1;1;1]),diag([1e-5;1e-3;1e-3;1e-3]));
    Q = reshape(-(kron(eye(8),H') + kron(H',eye(8))) \ P(:),8,8);
    rho = 16.3;
    epsilon = 0.0075;
    kd = diag(Kd);

    
    if any(kd*t_sample >= 1)
        error("Kd*Ts >= 1: no boundary layer avoids ringing at this sample time.");
    end
    eps_jury = max(rho*diag(Q(5:8,5:8)).*t_sample./(1 - kd*t_sample));
    if epsilon < eps_jury
        error("epsilon = %.3g below the Jury bound %.3g.",epsilon,eps_jury);
    end


    % Joint limits

    q_min = [-1.5;-1.5;-1.5;-1.7];
    q_max = [1.5;1.5;1.4;1.97];
    margin = deg2rad(10);
    e_max = 1.0;

    % Torque to current conversion factors
    deg2rad_f = pi/180;
    mA2A = 1/1000;
    A2mA = 1000;

    % Preallocate arrays for data logging
    t = zeros(1,N);
    dt = zeros(1,N);
    q = zeros(4,N+1);
    qdot = zeros(4,N+1);
    qdot_hat = zeros(4,N+1);
    current = zeros(4,N+1);
    tau = zeros(4,N);
    e = zeros(4,N);
    w = zeros(4,N);
    z = zeros(4,N);
    raw = zeros(3,4,N);
    cmd_mA = zeros(4,N);
    kLast = 0;
    kRead = 0;
    stopFlag = "complete";
    runError = [];
    errMsg = "";

    % Create a unique tag for the log file based on the parameters used in this run

    if use_Fc, fcTag = "_Fc" + strjoin(string(Fc_hat'),"-"); else, fcTag = "_noFc"; end
    tag = "rho" + rho + "_eps" + round(epsilon,5) + "_Kp" + strjoin(string(diag(Kp)'),"-") + "_Kd" + strjoin(string(diag(Kd)'),"-") + fcTag + "_Ts" + t_sample + "_pf" + pf_scale + "_vraw";
    stamp = string(datetime("now","Format","yyyyMMdd_HHmmss"));
    if ~exist(dataDir,'dir'), mkdir(dataDir); end
    logFile = fullfile(dataDir,"robot_task2_" + tag + "_" + stamp + ".log");
    diary(char(logFile));
    fprintf("Run %s, Kp = [%s], Kd = [%s], rho = %g, eps = %.3g, Ts = %g, tau_max = %g, friction comp = [%s]\n",stamp,num2str(diag(Kp)'),num2str(diag(Kd)'),rho,epsilon,t_sample,tau_max,num2str(pf_ctrl','%.3f '));

    robot = Robot();
    stopGuard = onCleanup(@() stop_robot(robot));

    % execute the control loop

    try
        input("SUPPORT THE ARM, then press Enter to move to q(0) (position mode)... ","s");
        robot.writeMode('p');
        robot.writeTime(3);
        robot.writeMotorState(true);
        robot.writeJoints((q_start/deg2rad_f)');
        pause(4);

        robot.writeMode('c');
        robot.writeCurrents((torque_to_current(G_fun(q_start,p))*A2mA)');

        % ===== CONTROL LOOP: =====
        t0 = tic;
        for k =  1:N
            tloop = tic;
            t(k) = toc(t0);

            r = robot.getJointsReadings();
            raw(:,:,k) = r;
            kRead = k;

            % convert the readings to joint positions, velocities and currents

            q(:,k) = r(1,:)'*deg2rad_f;
            qdot(:,k) = r(2,:)'*deg2rad_f;
            current(:,k) = r(3,:)'*mA2A;

            if k == 1
                q_0 = q(:,1);
                fprintf("Measured q(0) = [%s] deg\n",num2str(q_0'/deg2rad_f,'%.2f '));
            end

            % joint limit safeguard: breaks the loop when the joint limits are close to being reached.

            if any(q(:,k)<q_min+margin) || any(q(:,k)>q_max-margin)
                stopFlag = "joint_limit";
                fprintf("Joint limit reached at t = %.3f s, q = [%s] deg\n",t(k),num2str(q(:,k)'/deg2rad_f,'%.2f '));
                break;
            end

            % control errors

            e(:,k)= q_d - q(:,k);

            if any(abs(e(:,k))>e_max) || any(~isfinite(q(:,k)))
                stopFlag = "error_limit";
                warning("Error too large at t = %.2f s, stopping.",t(k));
                break;
            end

            % torque commands
            [tau(:,k),w(:,k),z(:,k)] = robust_controller(q(:,k),qdot(:,k),q_d,qdot_d,qddot_d,Kp,Kd,Q,rho,epsilon,p,pf_ctrl);
            tau(:,k) = tau(:,k) + use_Fc*Fc_hat.*tanh(e(:,k)/e0);

            % saturation of the torque commands to the maximum allowed torque
            tau(:,k) = min(max(tau(:,k),-tau_max),tau_max);

            cmd_mA(:,k) = torque_to_current(tau(:,k))*A2mA;
            robot.writeCurrents(cmd_mA(:,k)');

            kLast = k;
            qdot_hat(:,k) = qdot(:,k);

            while toc(tloop) < t_sample
  
            end

            dt(k) = toc(tloop);
        end

        % ===== END OF CONTROL LOOP =====

        % last valid reading: finite and inside the joint limits (a failed read returns -180 deg)
        kValid = kRead;
        while kValid > 0 && ~(all(isfinite(q(:,kValid))) && all(q(:,kValid) > q_min) && all(q(:,kValid) < q_max))
            kValid = kValid - 1;
        end

        % hold torque: gravity on joints 2-4, zero on joint 1 (no gravity, leftover torque spins the base)
        if kValid > 0
            tau_end = G_fun(q(:,kValid),p);
            tau_end(1) = 0;
        else
            tau_end = zeros(4,1);
        end
        tau_end = min(max(tau_end,-tau_max),tau_max);
        robot.writeCurrents((torque_to_current(tau_end)*A2mA)');

        % switch to position mode at the present position (stop_robot via stopGuard)
        fprintf("Run ended (%s): holding the present position in position mode\n",stopFlag);
        clear stopGuard

    catch runError
        stopFlag = "error";
        errMsg = string(runError.message);
        fprintf("Run error: %s\n",errMsg);
    end

    % error path: make sure stop_robot has run (does nothing if it already did)
    clear stopGuard

    idx = 1:kRead;
    t = t(idx); dt = dt(idx); e = e(:,idx); tau = tau(:,idx); cmd_mA = cmd_mA(:,idx);
    w = w(:,idx); z = z(:,idx);
    q = q(:,idx); qdot = qdot(:,idx); qdot_hat = qdot_hat(:,idx); current = current(:,idx); raw = raw(:,:,idx);
    tau_meas = current_to_torque(current);
    if ~exist('q_0','var'), q_0 = []; end

    
    % saving the logs

    fname = fullfile(dataDir,"robot_task2_" + tag + "_" + stopFlag + "_" + stamp + ".mat");
    save(fname,'t','dt','q','qdot','qdot_hat','current','tau','tau_meas','cmd_mA','raw','e','w','z','q_0','q_d', ...
        'Kp','Kd','Q','P','rho','epsilon','t_sample','T_f','tau_max','q_min','q_max','margin','e_max','p','pf','pf_ctrl','Fc_hat','e0','use_Fc', ...
        'stopFlag','errMsg','kLast','kRead');
    fprintf("Stopped (%s). Saved %d samples (%d commanded) to %s\n",stopFlag,kRead,kLast,fname);

    diary off;

    if ~isempty(runError), rethrow(runError); end
end
