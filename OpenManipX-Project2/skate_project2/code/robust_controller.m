% robust dynamics controller implementation (Siciliano 8.5.3)
%   tau = M_hat*(qddot_d + Kd*e_dot + Kp*e + w) + C_hat*qdot + G_hat + Fv_hat*qdot
%   z = D'*Q*xi, xi = [e; e_dot], D = [0; I];  w = rho*z/||z|| (||z|| >= eps), rho*z/eps (||z|| < eps)
% assumes (8.72) ||qddot_d|| <= Q_M, (8.73) ||I - M^-1*M_hat|| <= alpha < 1, (8.74) ||n_tilde|| <= Phi,
% (8.75) M(q) > 0, Kp, Kd > 0 (Q > 0 from 8.81), and rho >= ||eta|| (8.85),
% eta = (I - M^-1*M_hat)*y - M^-1*n_tilde; values chosen in problem_2.m
% also assumes q and qdot measured exactly and tau applied exactly

function [tau,w,z] = robust_controller(q,qdot,q_d,qdot_d,qddot_d,Kp,Kd,Q,rho,epsilon,p,pf)

    % error 
    e = q_d -q;
    e_dot = qdot_d - qdot;

    % error state 
    xi = [e;e_dot];
    z = Q(5:8,:)*xi;

    % z and w for robust term
    
    if norm(z) >= epsilon
        w = rho*z/norm(z);
    else
        w = rho*z/epsilon;
    end

    % desired acceleration with robust term
    acc_des = qddot_d + Kd*e_dot + Kp*e + w;

    % computed torque law
    tau = M_fun(q,p)*acc_des + C_fun(q,qdot,p)*qdot + G_fun(q,p) + ViscousFriction_fun(qdot,pf);

end