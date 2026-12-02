clear;clc;

codeDir = fileparts(mfilename('fullpath'));
addpath(fullfile(codeDir,'generated_dynamics'));

[p,pf] = load_model();
q_0 = [0.1;0.1;0.1;0];
q_d = [0.50;-0.35;0.30;0.15];

wn_des = 5;            % design rate, from robot sampling limit wn*Ts <= 0.2 at Ts = 0.04
Ts_list = [0.001 0.01 0.04];

%% A. validate the sampled-data model with the current Task 1 gains

Kp = 25*eye(4);
Kd = 10*eye(4);
fprintf('=== A. Task 1 gains (Kp=25, Kd=10), delta = 0 ===\n');
for Ts = Ts_list
    [z,zeta,wn,rmax] = closed_loop_poles(Kp,Kd,Ts,0,p,pf,q_d);
    print_poles(sprintf('Ts = %.3f',Ts),z,zeta,wn,rmax);
end

%% B1. exact discrete pole placement for the decoupled double integrator

fprintf('\n=== B1. discrete pole placement, double pole at r = exp(-wn*Ts) ===\n');
for Ts = [0.01 0.04]
    r = exp(-wn_des*Ts);
    kp = (1-r)^2/Ts^2;
    kd = (1-r)*(3+r)/(2*Ts);
    fprintf('Ts = %.2f : r = %.4f  kp = %.2f  kd = %.2f   (continuous: kp = %d, kd = %d)\n', ...
        Ts,r,kp,kd,wn_des^2,2*wn_des);
end

%% B2. joints 3-4 damping: fastest worst-case decay (min rmax at Ts = 0.01), min zeta >= 0.7

Kp = wn_des^2*eye(4);
Kd_of = @(z34) diag(2*wn_des*[1 1 z34 z34]);
cost = @(z34) ctc_cost(Kp,Kd_of(z34),p,pf,q_d);
[z34_opt,c_opt] = fminbnd(cost,0.5,3);

fprintf('\n=== B2. CTC zeta_34 optimization ===\n');
[~,zeta_opt,~,r_opt] = closed_loop_poles(Kp,Kd_of(z34_opt),0.01,0,p,pf,q_d);
fprintf('zeta_34* = %.3f   (cost = %.4f, rmax = %.4f, min zeta = %.3f)\n',z34_opt,c_opt,r_opt,min(zeta_opt));
for Ts = [0.01 0.04]
    [z,zeta,wn,rmax] = closed_loop_poles(Kp,Kd_of(z34_opt),Ts,0,p,pf,q_d);
    print_poles(sprintf('zeta_34* , Ts = %.2f',Ts),z,zeta,wn,rmax);
end

%% C. robust controller: lambda -> P, rho from Lyapunov bound, epsilon from Jury condition

delta = 1;
alpha = delta/(1+delta);
Kp = 25*eye(4);
Kd = 10*eye(4);
kp = Kp(1,1); kd = Kd(1,1);

lambda = wn_des;
p2 = (kd/lambda - 1)/kp;
H = [zeros(4) eye(4); -Kp -Kd];
P = blkdiag(eye(4),p2*eye(4));
Q = reshape(-(kron(eye(8),H') + kron(H',eye(8))) \ P(:),8,8);
q2 = Q(1,5); q3 = Q(5,5);

e0 = q_d - q_0;
rho = alpha/(1-alpha)*norm(Kp*e0);

fprintf('\n=== C. robust controller (delta = %g, alpha = %.2f) ===\n',delta,alpha);
fprintf('lambda = %g -> p2 = %.4f, q2 = %.4f, q3 = %.4f, q2/q3 = %.2f\n',lambda,p2,q2,q3,q2/q3);
fprintf('rho >= alpha/(1-alpha)*||Kp*e0|| = %.2f\n',rho);

for Ts = [0.01 0.04]
    eps_min = rho*q3*Ts/(1 - kd*Ts);
    eps_sel = 1.2*eps_min;
    Kp_eff = Kp + (rho/eps_sel)*q2*eye(4);
    Kd_eff = Kd + (rho/eps_sel)*q3*eye(4);
    fprintf('\nTs = %.2f : eps_min = %.2e, eps = %.2e -> layer gains Kp_eff = %.1f, Kd_eff = %.1f, Kd_eff*Ts = %.2f\n', ...
        Ts,eps_min,eps_sel,Kp_eff(1,1),Kd_eff(1,1),Kd_eff(1,1)*Ts);
    for d = [0 delta]
        [z,zeta,wn,rmax] = closed_loop_poles(Kp_eff,Kd_eff,Ts,d,p,pf,q_d);
        print_poles(sprintf('robust layer, delta = %g',d),z,zeta,wn,rmax);
    end
end

function c = ctc_cost(Kp,Kd,p,pf,q_d)
    % minimize the spectral radius at Ts = 0.01 (fastest worst-case decay)
    % penalties: min damping below 0.7, instability at Ts = 0.04
    [~,zeta,~,r01] = closed_loop_poles(Kp,Kd,0.01,0,p,pf,q_d);
    [~,~,~,r04] = closed_loop_poles(Kp,Kd,0.04,0,p,pf,q_d);
    c = r01 + 10*max(0,0.7 - min(zeta)) + 10*max(0,r04 - 0.999);
end

function print_poles(label,z,zeta,wn,rmax)
    % one line per pole (complex pairs shown once), sorted by frequency
    keep = imag(z) >= -1e-12;
    [~,idx] = sort(wn(keep));
    zk = z(keep); zk = zk(idx);
    zt = zeta(keep); zt = zt(idx);
    wk = wn(keep); wk = wk(idx);
    fprintf('%s : rmax = %.4f\n',label,rmax);
    for i = 1:numel(zk)
        fprintf('    wn = %8.3f rad/s   zeta = %6.3f   |z| = %.4f   %s\n', ...
            wk(i),zt(i),abs(zk(i)),repmat('(pair)',1,abs(imag(zk(i)))>1e-12));
    end
end
