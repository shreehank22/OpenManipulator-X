function [tau, x, J] = workspace_controller(q, dq, xd, dxd, ddxd, p, pf, Kp, Kd)
% Workspace computed torque control. All angles are in radians.
[x, J, Jdot] = workspace_kinematics(q, dq, p);

% The inverse Jacobian is not usable near a singular configuration.
if rcond(J) < 1e-8
    error('Workspace Jacobian is singular or nearly singular.');
end

error_position = xd - x;
error_velocity = dxd - J*dq;
workspace_acceleration = ddxd + Kd*error_velocity + Kp*error_position;
joint_acceleration = J \ (workspace_acceleration - Jdot*dq);

tau = M_fun(q,p)*joint_acceleration + C_fun(q,dq,p)*dq ...
    + G_fun(q,p) + ViscousFriction_fun(dq,pf);
end
function [x,J,Jdot] = workspace_kinematics(q,dq,p)
%WORKSPACE_KINEMATICS Analytic position/pitch Jacobian and time derivative.
a1=p(3); d2=p(4); a2=p(5); le=p(6);
a=q(2); b=q(2)+q(3); c=b+q(4);
da=dq(2); db=dq(2)+dq(3); dc=db+dq(4);
r=a1*cos(a)+d2*sin(a)+a2*cos(b)+le*cos(c);
rj=[-a1*sin(a)+d2*cos(a)-a2*sin(b)-le*sin(c), ...
    -a2*sin(b)-le*sin(c), -le*sin(c)];
zj=[-a1*cos(a)-d2*sin(a)-a2*cos(b)-le*cos(c), ...
    -a2*cos(b)-le*cos(c), -le*cos(c)];
rdot=rj*dq(2:4);
rjdot=[-a1*cos(a)*da-d2*sin(a)*da-a2*cos(b)*db-le*cos(c)*dc, ...
    -a2*cos(b)*db-le*cos(c)*dc, -le*cos(c)*dc];
zjdot=[a1*sin(a)*da-d2*cos(a)*da+a2*sin(b)*db+le*sin(c)*dc, ...
    a2*sin(b)*db+le*sin(c)*dc, le*sin(c)*dc];
c1=cos(q(1)); s1=sin(q(1)); w=dq(1);
x=[p(1)+c1*r; s1*r; p(2)-a1*sin(a)+d2*cos(a)-a2*sin(b)-le*sin(c); c];
J=[-s1*r, c1*rj; c1*r, s1*rj; 0,zj; 0,1,1,1];
Jdot=[-c1*w*r-s1*rdot, -s1*w*rj+c1*rjdot; ...
      -s1*w*r+c1*rdot, c1*w*rj+s1*rjdot; ...
      0,zjdot; 0,0,0,0];
end