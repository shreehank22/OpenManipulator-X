% inverse controller implementation 

function [tau] = inverse_controller(q,qdot,q_d,qdot_d,qddot_d,Kp,Kd,p,pf)

    % error 
    e = q_d -q;
    e_dot = qdot_d - qdot;

    % desired acceleration 
    acc_des = qddot_d + Kd*e_dot + Kp*e;

    % computed torque law
    tau = M_fun(q,p)*acc_des + C_fun(q,qdot,p)*qdot + G_fun(q,p) + ViscousFriction_fun(qdot,pf);

end 


