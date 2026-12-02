% workspace controller implementation

function [tau,x,e] = workspace_controller(q,qdot,xd,xd_dot,xd_ddot,Kp,Kd,p,pf)

    J = analytic_jacobian(q,p);
    Jdot = analytic_jacobian_dot(q,qdot,p);
    x = [FK_fun(q,p); q(2)+q(3)+q(4)];
    xdot = J*qdot;

    % error and its derivative for workspace control
    e = xd - x;

    e_dot = xd_dot - xdot;

   M = M_fun(q,p);
   C = C_fun(q,qdot,p);
   G = G_fun(q,p);
   Fv = diag(pf);

   % Mass, Coriolis, and gravity in task space
   
   Mt = J'\(M/J);
   Ct = J'\(C - M*(J\Jdot))/J;
   Nt = J'\(G+Fv*qdot);
   Ft = Mt*(xd_ddot+Kd*e_dot+Kp*e)+Ct*xdot+Nt;

   tau = J'*Ft;
end
