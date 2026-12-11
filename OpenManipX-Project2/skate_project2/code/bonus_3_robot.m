
function bonus_3_robot()

    codeDir = fileparts(mfilename('fullpath'));
    addpath(fullfile(codeDir,'Communication_Code'));
    addpath(fullfile(codeDir,'generated_dynamics'));
    init_libs(codeDir);  
    dataDir = fullfile(codeDir,'..','data');

    [p,pf] = load_model();
    q_hold = [0.50;-0.35;0.30;0.15];                    
    x_hold = [FK_fun(q_hold,p); sum(q_hold(2:4))];      
    xd_dot = zeros(4,1);
    xd_ddot = zeros(4,1);

    K = diag([100;100;100;1]);   
    D = diag([2;2;2;0.01]);

    comp_fric = true;
    pf_scale = 0.5;
    pf_ctrl = pf_scale*pf;

    comp_coul = true;
    Fc_hat = [0.03;0.17;0.16;0.08];   
    tau0 = 0.3;                    
    tau_max = 1.5;               

   

    t_sample = 0.01;
    Ts_robot = 0.0101;          
    T_max = 20;                 
    N = round(T_max/t_sample);
    f_v = Inf;                   
    a_v = exp(-2*pi*f_v*t_sample);

    phase_t = [0 2 5 7 10 12 15];
    phase_msg = ["free (do not touch)", ...
        "PUSH DOWN (-z) by hand about 2 cm and hold steady", ...
        "RELEASE at once (free return)", ...
        "PUSH along x (toward the base) about 2 cm and hold steady", ...
        "RELEASE at once (free return)", ...
        "PUSH sideways along y about 2 cm and hold steady", ...
        "RELEASE at once (free return), run ends at 20 s"];
    win_base = [0.5 2];


    q_min = [-1.5;-1.5;-1.5;-1.7];
    q_max = [1.5;1.5;1.4;1.97];
    margin = deg2rad(10);
    ptil_max = 0.06;
    q_ref = q_hold;


    deg2rad_f = pi/180;
    mA2A = 1/1000;
    A2mA = 1000;


    t = zeros(1,N);
    dt = zeros(1,N);
    q = zeros(4,N+1);
    qdot = zeros(4,N+1);
    qdot_hat = zeros(4,N+1);
    current = zeros(4,N+1);
    tau = zeros(4,N);
    x = zeros(4,N);
    ex = zeros(4,N);
    raw = zeros(3,4,N);
    cmd_mA = zeros(4,N);
    kLast = 0;
    kRead = 0;
    phase = 1;
    q_0 = [];
    hStop = [];
    stopFlag = "ctrlc";
    runError = [];
    errMsg = "";

    tag = "K" + strjoin(string(diag(K)'),"-") + "_D" + strjoin(string(diag(D)'),"-") + ...
        "_Ts" + t_sample + "_vdiff_fv" + f_v + "_coul" + comp_coul + "_pf" + pf_scale;
    stamp = string(datetime("now","Format","yyyyMMdd_HHmmss"));
    if ~exist(dataDir,'dir'), mkdir(dataDir); end
    logFile = fullfile(dataDir,"robot_bonus3_" + tag + "_" + stamp + ".log");
    diary(char(logFile));
    fprintf("Run %s, K = [%s], D = [%s], hand pushes until STOP, Ts = %g, tau_max = %g\n", ...
        stamp,num2str(diag(K)'),num2str(diag(D)'),t_sample,tau_max);

    [simOK,sim_ptil] = verify_gains_sim(K,D,Ts_robot,p,pf,pf_ctrl,q_hold,x_hold,comp_fric,tau_max);
    fprintf("Simulation check at Ts = %g s: stable = %d, p~ (5-6 s) = [%s] mm, predicted K^-1 f = [%s] mm\n", ...
        Ts_robot,simOK,num2str(1e3*sim_ptil','%.1f '),num2str(1e3*(K(1:3,1:3)\[0;0;-2])','%.1f '));
    if ~simOK
        diary off;
        error("The gains are not stable in simulation at Ts = %g s: change them before running the robot.",Ts_robot);
    end

    robot = Robot();
    guard = onCleanup(@() stop_robot(robot));

    try
        input("SUPPORT THE ARM, then press Enter to move to the hold pose (position mode)... ","s");
        robot.writeMode('p');
        robot.writeTime(3);
        robot.writeMotorState(true);
        robot.writeJoints((q_hold/deg2rad_f)');
        pause(4);

        hStop = figure('Name','Bonus 3 robot: STOP','NumberTitle','off','MenuBar','none','ToolBar','none', ...
            'Units','pixels','Position',[100 100 320 140]);
        setappdata(hStop,'stop',false);
        uicontrol(hStop,'Style','pushbutton','String','STOP','FontSize',24,'Units','normalized', ...
            'Position',[0.05 0.1 0.9 0.8],'Callback',@(src,~) setappdata(ancestor(src,'figure'),'stop',true));
        hStop.KeyPressFcn = @(fig,~) setappdata(fig,'stop',true);
        hStop.CloseRequestFcn = @(fig,~) setappdata(fig,'stop',true);
        drawnow;

        input("SUPPORT THE ARM, then press Enter to switch to current mode and start (hands off until told)... ","s");
        robot.writeMode('c');

        t0 = tic;
        for k = 1:N
            tLoop = tic;
            t(k) = toc(t0);

            if phase <= numel(phase_t) && t(k) >= phase_t(phase)
                fprintf("t = %5.1f s: %s\n",t(k),phase_msg(phase));
                beep;
                phase = phase + 1;
            end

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

            if any(q(:,k) < q_min + margin) || any(q(:,k) > q_max - margin) || any(~isfinite(q(:,k)))
                stopFlag = "limit"; warning("Joint limit at t = %.2f s, stopping.",t(k)); break;
            end

            [tau(:,k),x(:,k),ex(:,k)] = impedance_controller(q(:,k),qdot_hat(:,k),x_hold,xd_dot,xd_ddot, ...
                K,D,p,pf_ctrl,comp_fric);

            % adding coulomb friction compensation if enabled
            if comp_coul
                tau_s = analytic_jacobian(q(:,k),p)'*K*ex(:,k);
                tau(:,k) = tau(:,k) + Fc_hat.*tanh(tau_s/tau0);
            end

            if norm(ex(1:3,k)) > ptil_max
                stopFlag = "ptil_limit"; warning("|p~| = %.1f mm at t = %.2f s, stopping.",1e3*norm(ex(1:3,k)),t(k)); break;
            end

            tau(:,k) = min(max(tau(:,k),-tau_max),tau_max);

            cmd_mA(:,k) = torque_to_current(tau(:,k))*A2mA;
            robot.writeCurrents(cmd_mA(:,k)');
            kLast = k;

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

    hold_currents();
    fprintf("Run ended (%s): holding the present position in position mode\n",stopFlag);
    clear guard
    finish_run();
    if ~isempty(runError), rethrow(runError); end

    function hold_currents()
        try
            kValid = kRead;
            while kValid > 0 && ~(all(isfinite(q(:,kValid))) && all(q(:,kValid) > q_min) && all(q(:,kValid) < q_max))
                kValid = kValid - 1;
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
        if ~isempty(hStop) && isvalid(hStop), delete(hStop); end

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


        idx = 1:kRead;
        t = t(idx); dt = dt(idx); tau = tau(:,idx); cmd_mA = cmd_mA(:,idx); x = x(:,idx); ex = ex(:,idx);
        q = q(:,idx); qdot = qdot(:,idx); qdot_hat = qdot_hat(:,idx); current = current(:,idx); raw = raw(:,:,idx);
        tau_meas = current_to_torque(current);
        ptil = -ex(1:3,:);

        fname = fullfile(dataDir,"robot_bonus3_" + tag + "_" + stopFlag + "_" + stamp + ".mat");
        save(fname,'t','dt','q','qdot','qdot_hat','f_v','current','tau','tau_meas','cmd_mA','raw','x','ex','ptil', ...
            'q_0','q_hold','x_hold','K','D','phase_t','win_base', ...
            'q_ref','t_sample','T_max','tau_max','q_min','q_max','margin','ptil_max','p','pf','pf_ctrl','pf_scale','comp_fric', ...
            'comp_coul','Fc_hat','tau0','Ts_robot','simOK','sim_ptil', ...
            'stopFlag','errMsg','kLast','kRead');
        fprintf("Stopped (%s). Saved %d samples (%d commanded) to %s\n",stopFlag,kRead,kLast,fname);

        if kLast == 0
            diary off;
            return;
        end
        idx = 1:kLast;
        t = t(idx); dt = dt(idx); tau = tau(:,idx); ptil = ptil(:,idx);


        inBase = t >= win_base(1) & t < win_base(2);
        if any(inBase)
            dp = ptil - mean(ptil(:,inBase),2);
        else
            dp = ptil;
        end
        fprintf("  p~ baseline (%g-%g s) = [%s] mm\n",win_base,num2str(1e3*mean(ptil(:,inBase),2)','%.2f '));
        fprintf("  max |p~| during pushes (after %g s) = [%s] mm\n",phase_t(2),num2str(1e3*max(abs(dp(:,t >= phase_t(2))),[],2)','%.1f '));
        fprintf("  max |tau| = [%s] N m, dt mean = %.4f s, max = %.4f s\n",num2str(max(abs(tau),[],2)','%.3f '),mean(dt),max(dt));
        if mean(dt) > 1.1*t_sample
            fprintf(2,"  the loop did not keep up with Ts = %g s (mean dt %.4f s)\n",t_sample,mean(dt));
        end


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
            xline(phase_t(2:end),':','Color',[0.4 0.4 0.4]);
            xlim([0 t(end)]);
            grid on; set(gca,'TickLabelInterpreter','latex');
            ylabel("$\tilde p_" + axs(i) + "$ [mm]",'Interpreter','latex');
        end
        xlabel(tl,'$t$ [s]','Interpreter','latex');
        title(tl,'Bonus 3 robot: deviation under hand pushes (baseline removed)','Interpreter','latex');

        exportgraphics(f1,fullfile(figDir,base + "_ptil.png"),'Resolution',300);
        f1.Visible = "on";
        fprintf("  figure saved to %s\n",figDir);
        fprintf("  console log saved to %s\n",logFile);
        diary off;
    end
end

function [ok,ptil_ss] = verify_gains_sim(K,D,Ts,p,pf,pf_ctrl,q_d,x_d,comp_fric,tau_max)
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
        tau = impedance_controller(xs(1:4),xs(5:8),x_d,zeros(4,1),zeros(4,1),K,D,p,pf_ctrl,comp_fric);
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
    ok = ok && all(isfinite(ptil_ss)) && max(abs(pz(:,tt >= 9)),[],'all') < 1e-3;
end

function init_libs(codeDir)
    run(fullfile(codeDir,'init_libraries.m'));
end
