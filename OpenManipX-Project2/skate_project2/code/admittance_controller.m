% admittance controller implementation

function [tau,pc_next,pcdot_next,pc_ddot] = admittance_controller(q,qdot,pd,pd_dot,pd_ddot,phid,fext,pc,pcdot,adm,Kp,Kd,p,pf,Ts)

    % error between compliant and desired reference
    e = pc - pd;
    e_dot = pcdot - pd_dot;

    % admittance model: Md*(pc_ddot - pd_ddot) + Dd*e_dot + Kd_adm*e = fext
    pc_ddot = pd_ddot + adm.Md\(fext - adm.Dd*e_dot - adm.Kd*e);

    % compliant reference for the inner workspace loop (pitch held at phid)
    xc = [pc; phid];
    xc_dot = [pcdot; 0];
    xc_ddot = [pc_ddot; 0];

    tau_ws = workspace_controller(q,qdot,xc,xc_dot,xc_ddot,Kp,Kd,p,pf);

    % cancel the measured force so the inner loop tracks pc exactly
    J = analytic_jacobian(q,p);
    tau = tau_ws - J(1:3,:)'*fext;

    % semi-implicit (symplectic) Euler update of the admittance state
    pcdot_next = pcdot + Ts*pc_ddot;
    pc_next = pc + Ts*pcdot_next;
end

