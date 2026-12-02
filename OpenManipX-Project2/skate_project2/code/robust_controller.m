% robust dynamics controller implementation 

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