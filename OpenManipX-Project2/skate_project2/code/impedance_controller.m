% impedance controller implementation (no force measurement, spec 6.5)

function [tau,x,e] = impedance_controller(q,qdot,xd,xd_dot,xd_ddot,K,D,p,pf,comp_fric)

    % comp_fric: compensate viscous friction Fv*qdot (default true, spec 6.5 item 4)
    if nargin < 10 || isempty(comp_fric)
        comp_fric = true;
    end

    J = analytic_jacobian(q,p);
    Jdot = analytic_jacobian_dot(q,qdot,p);
    x = [FK_fun(q,p); q(2)+q(3)+q(4)];
    xdot = J*qdot;

    % error and its derivative
    e = xd - x;
    e_dot = xd_dot - xdot;

    M = M_fun(q,p);
    C = C_fun(q,qdot,p);
    G = G_fun(q,p);
    Fv = diag(pf);

    % mass, Coriolis, and gravity + friction in task space
    Mt = J'\(M/J);
    Ct = J'\(C - M*(J\Jdot))/J;
    
    if comp_fric
        Nt = J'\(G + Fv*qdot);
    else
        Nt = J'\G;  % friction left in the plant acts as extra damping J^-T*Fv*J^-1
    end

    % spring K and damper D attached to xd, natural inertia Mt kept
    % (Ct*xd_dot, not Ct*xdot, so that Mt_dot - 2Ct skew symmetry gives Vdot = -e_dot'*D*e_dot)
    Ft = Mt*xd_ddot + Ct*xd_dot + Nt + D*e_dot + K*e;

    tau = J'*Ft;
end
