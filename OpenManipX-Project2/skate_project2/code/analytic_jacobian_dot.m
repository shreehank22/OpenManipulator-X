% derivative of analytical Jacobian 

function Jdot = analytic_jacobian_dot(q,qd,p)
    % geometry from p(1:6) = [a0 d1 a1 d2 a2 ell_e] (ell_e = 0.126, spec 6.1)
    params = struct('a1',p(3),'d2',p(4),'a2',p(5),'ell_e',p(6));

    c1 = cos(q(1));
    s1 = sin(q(1));
    c2 = cos(q(2));
    s2 = sin(q(2));
    c23 = cos(q(2) + q(3));
    s23 = sin(q(2) + q(3));
    c234 = cos(q(2) + q(3) + q(4));
    s234 = sin(q(2) + q(3) + q(4));

    A = params.a1*c2 + params.d2*s2 + params.a2*c23 + params.ell_e*c234;
    B = -params.a1*s2 + params.d2*c2 - params.a2*s23 - params.ell_e*s234;
    C = -params.a2*s23 - params.ell_e*s234;
    D = -params.ell_e*s234;
    E = -params.a2*c23 - params.ell_e*c234;
    F = -params.ell_e*c234;

    A_dot = (-params.a1*s2 + params.d2*c2)*qd(2) + (-params.a2*s23)*(qd(2)+qd(3)) + (-params.ell_e*s234)*(qd(2)+qd(3)+qd(4));
    B_dot = (-params.a1*c2 - params.d2*s2)*qd(2) + (-params.a2*c23)*(qd(2)+qd(3)) + (-params.ell_e*c234)*(qd(2)+qd(3)+qd(4));
    C_dot = (-params.a2*c23)*(qd(2)+qd(3)) + (-params.ell_e*c234)*(qd(2)+qd(3)+qd(4));
    D_dot = (-params.ell_e*c234)*(qd(2)+qd(3)+qd(4));
    E_dot = (params.a2*s23)*(qd(2)+qd(3)) + (params.ell_e*s234)*(qd(2)+qd(3)+qd(4));
    F_dot = (params.ell_e*s234)*(qd(2)+qd(3)+qd(4));

    Jdot = [-c1*A*qd(1) - s1*A_dot, -s1*B*qd(1) + c1*B_dot, -s1*C*qd(1) + c1*C_dot, -s1*D*qd(1) + c1*D_dot;
             -s1*A*qd(1) + c1*A_dot,  c1*B*qd(1) + s1*B_dot,  c1*C*qd(1) + s1*C_dot,  c1*D*qd(1) + s1*D_dot;
             0,                       -A_dot,                 E_dot,                 F_dot;
             0,                        0,                     0,                     0];
end