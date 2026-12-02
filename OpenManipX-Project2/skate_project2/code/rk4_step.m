
% use rk4 to integrate the state of the system forward in time

function [x_next] = rk4_step(x,tau,h,t,plant_params)

    % compute the four slopes
    k1 = state_derivative(t,x,tau,plant_params);
    k2 = state_derivative(t+0.5*h,x + 0.5*h*k1,tau,plant_params);
    k3 = state_derivative(t+0.5*h,x + 0.5*h*k2,tau,plant_params);
    k4 = state_derivative(t+h,x + h*k3,tau,plant_params);

    x_next = x + (h/6)*(k1 + 2*k2 + 2*k3 + k4);
end


function [dx] = state_derivative(t,x,tau,plant_params)
    p = plant_params.p;
    pf = plant_params.pf;
    M = plant_params.M;

    q = x(1:4);
    qd = x(5:8);

    r = tau-C_fun(q,qd,p)*qd-G_fun(q,p)-ViscousFriction_fun(qd,pf);

    if isfield(plant_params,'fext') && ~isempty(plant_params.fext)
        % external force at the end effector enters as Jp' * fext (spec 6.1)
        Ja = analytic_jacobian(q,p);
        r = r + Ja(1:3,:)'*plant_params.fext(t,q);
    end

    qdd = M(q)\r;

    dx = [qd; qdd];
end
