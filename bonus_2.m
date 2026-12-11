%% Bonus Task 2: admittance control, external push and wall contact
clear; clc; close all;
root = fileparts(mfilename('fullpath'));
addpath(fullfile(root,'generated_dynamics'));
R = load(fullfile(root,'Identification','identification_result.mat'));
a = R.x_opt_vec(:);
p = [R.p(1:6); a(1:16); R.id_info.g]; pf = a(17:20);
Ts = 0.01; t = 0:Ts:10; N = numel(t);
Kp = 25*eye(4); Kd = 10*eye(4); % workspace inner-loop gains

for scenario = 1:2
    if scenario == 1
        name = 'A: external push';
        q0 = [0.50; -0.35; 0.30; 0.15];
    else
        name = 'B: wall contact';
        q0 = [0; 0; 0; pi/4];
    end
    q = zeros(4,N); dq = zeros(4,N); x = zeros(4,N); xd = zeros(4,N);
    pc = zeros(3,N); dpc = zeros(3,N); force = zeros(3,N); tau = zeros(4,N);
    q(:,1) = q0;
    x0 = workspace_kinematics(q0,zeros(4,1),p);
    pc(:,1) = x0(1:3); % measured initial end-effector position
    hold_pose = x0;
    for k = 1:N
        [xd(:,k),dxd,ddxd] = desired_trajectory(t(k),scenario,hold_pose);
        x(:,k) = workspace_kinematics(q(:,k),dq(:,k),p);
        force(:,k) = external_force(t(k),x(:,k),scenario);
        [tau(:,k),pc_next,dpc_next] = admittance_controller( ...
            q(:,k),dq(:,k),pc(:,k),dpc(:,k),xd(:,k),dxd,ddxd,force(:,k),Ts,p,pf,Kp,Kd);
        if k == N, break; end
        pc(:,k+1) = pc_next; dpc(:,k+1) = dpc_next;
        % Hold torque over Ts. Evaluate external force at every RK4 stage.
        state = [q(:,k); dq(:,k)]; h = Ts/10;
        for j = 1:10
            tj = t(k)+(j-1)*h;
            if scenario == 1
                % The push is constant on each sample interval. At a step
                % boundary, RK4 must use the force from this interval.
                f = @(tt,z) robot_dynamics(t(k),z,tau(:,k),p,pf,scenario);
            else
                % Wall force depends on position at each RK4 stage.
                f = @(tt,z) robot_dynamics(tt,z,tau(:,k),p,pf,scenario);
            end
            k1 = f(tj,state);
            k2 = f(tj+h/2,state+h*k1/2);
            k3 = f(tj+h/2,state+h*k2/2);
            k4 = f(tj+h,state+h*k3);
            state = state+h*(k1+2*k2+2*k3+k4)/6;
            if any(~isfinite(state))
                error('Scenario %s produced a nonfinite state at t=%.4f s.',name,tj+h);
            end
        end
        q(:,k+1) = state(1:4); dq(:,k+1) = state(5:8);
    end

    fprintf('\nScenario %s\n',name);
    if scenario == 1
        fprintf('Predicted ideal z deviation during push: -0.020 m\n');
        fprintf('Simulated z deviation just before push ends: %.6g m\n',x(3,find(t<6,1,'last'))-xd(3,find(t<6,1,'last')));
    else
        penetration = max(0,x(2,:)-0.03);
        fprintf('Ideal quasistatic wall force at 2 cm desired penetration: -1.818 N\n');
        fprintf('Maximum wall penetration: %.6g m; peak wall force: %.6g N\n',max(penetration),max(abs(force(2,:))));
        [~,peak_desired] = min(abs(t-6.25));
        fprintf('Simulated wall force at t=6.25 s: %.6g N (moving trajectory)\n',force(2,peak_desired));
    end
    figure('Name',[name ' position components']);
    labels = {'x (m)','y (m)','z (m)'};
    for i=1:3
        subplot(3,1,i); plot(t,xd(i,:),'--',t,pc(i,:),t,x(i,:)); grid on;
        ylabel(labels{i});
        if i==1, legend('Desired','Compliant reference','Actual'); end
    end
    xlabel('Time (s)');
    figure('Name',[name ' external force']);
    plot(t,force.'); grid on; xlabel('Time (s)'); ylabel('Force (N)'); legend('F_x','F_y','F_z');
    figure('Name',[name ' pitch']);
    plot(t,x(4,:),t,xd(4,:),'--'); grid on; xlabel('Time (s)'); ylabel('Pitch (rad)'); legend('Actual','Desired');
    figure('Name',[name ' torques']);
    plot(t,tau.'); grid on; xlabel('Time (s)'); ylabel('Torque (N m)'); legend('Joint 1','Joint 2','Joint 3','Joint 4');
    if scenario == 2
        figure('Name','Scenario B path');
        plot(xd(1,:),xd(2,:),'--',x(1,:),x(2,:),[0.14 0.26],[0.03 0.03],':');
        axis equal; grid on; xlabel('x (m)'); ylabel('y (m)'); legend('Desired','Actual','Wall');
    end
end

function [xd,dxd,ddxd] = desired_trajectory(t,scenario,hold_pose)
if scenario == 1
    xd = hold_pose; dxd = zeros(4,1); ddxd = zeros(4,1);
else
    w = 2*pi/5;
    xd = [0.20+0.05*cos(w*t); 0.05*sin(w*t); 0.10; pi/4];
    dxd = [-0.05*w*sin(w*t); 0.05*w*cos(w*t); 0; 0];
    ddxd = [-0.05*w^2*cos(w*t); -0.05*w^2*sin(w*t); 0; 0];
end
end

function fext = external_force(t,x,scenario)
if scenario == 1
    fext = [0;0;-2*double(t>=2 && t<6)];
else
    fext = [0;-1000*max(0,x(2)-0.03);0];
end
end

function dz = robot_dynamics(t,z,tau,p,pf,scenario)
q = z(1:4); dq = z(5:8);
[x,J] = workspace_kinematics(q,dq,p);
fext = external_force(t,x,scenario);
dz = [dq; M_fun(q,p) \ (tau + J(1:3,:).'*fext ...
    - C_fun(q,dq,p)*dq - G_fun(q,p) - ViscousFriction_fun(dq,pf))];
end
