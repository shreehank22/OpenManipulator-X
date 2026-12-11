function [tau, pc_next, dpc_next, x] = admittance_controller(q,dq,pc,dpc,xd,dxd,ddxd,fext,Ts,p,pf,Kp,Kd)
%ADMlTTANCE_CONTROLLER Admittance outer loop and workspace inner loop.
% pc and dpc are the current position and velocity of the admittance model.
Md = eye(3);
Dd = 20*eye(3);
Kd_adm = 100*eye(3);

% Admittance acceleration at this sample, held during the model update.
ddpc = ddxd(1:3) + Md \ (fext - Dd*(dpc-dxd(1:3)) ...
    - Kd_adm*(pc-xd(1:3)));
xc = [pc; xd(4)];
dxc = [dpc; dxd(4)];
ddxc = [ddpc; ddxd(4)];
[tau,x,J] = workspace_controller(q,dq,xc,dxc,ddxc,p,pf,Kp,Kd);
% Cancel the measured disturbance in the inner loop; it still drives the
% admittance model above and continues to act on the simulated robot.
tau = tau - J(1:3,:).'*fext;

% Constant-acceleration update of the admittance state for the next sample.
pc_next = pc + Ts*dpc + 0.5*Ts^2*ddpc;
dpc_next = dpc + Ts*ddpc;
end
