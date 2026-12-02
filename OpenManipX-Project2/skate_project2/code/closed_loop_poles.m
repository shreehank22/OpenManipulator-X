function [z,zeta,wn,rmax] = closed_loop_poles(Kp,Kd,Ts,delta,p,pf,q_d)
    % closed-loop poles of the sampled-data computed torque loop, linearized at (q_d, 0)
    % plant : M_true = (1+delta)*M_hat, continuous between samples
    % ctrl  : tau = M_hat*(Kp*e + Kd*edot) + C*qdot + G + Fv*qdot, held over Ts (ZOH)
    % z     : discrete poles (8x1), zeta/wn: equivalent continuous damping and frequency
    % rmax  : spectral radius (stable if < 1)

    Mhat = M_fun(q_d,p);
    Md = (1+delta)*Mhat;
    Fv = diag(pf);

    % gravity Jacobian at q_d (central differences; analysis only)
    h = 1e-6;
    Gq = zeros(4);
    for j = 1:4
        dq = zeros(4,1); dq(j) = h;
        Gq(:,j) = (G_fun(q_d+dq,p) - G_fun(q_d-dq,p))/(2*h);
    end

    % linearized plant: Md*ddq + Fv*dq + Gq*q = tau
    Ap = [zeros(4) eye(4); -Md\Gq, -Md\Fv];
    Bp = [zeros(4); Md\eye(4)];

    % exact ZOH discretization
    E = expm([Ap Bp; zeros(4,12)]*Ts);
    Phi = E(1:8,1:8);
    Gam = E(1:8,9:12);

    % linearized controller: dtau = -K*[dq; ddq]
    K = [Mhat*Kp - Gq, Mhat*Kd - Fv];

    z = eig(Phi - Gam*K);
    s = log(z)/Ts;
    wn = abs(s);
    zeta = -real(s)./wn;
    rmax = max(abs(z));
end
