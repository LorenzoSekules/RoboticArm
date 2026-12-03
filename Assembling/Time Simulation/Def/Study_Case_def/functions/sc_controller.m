function C = sc_controller(ctrlFile, rho0, q0)
% SC_CONTROLLER  Loads an LPV controller and computes bumpless initial
% conditions for the controller integrators at the initial rest state.
%
% The control law in Subsystem2 is u = K(rho) * x with
%   x = [ -2q_err_aocs ; -q_meas ; int(-2q_err_aocs) ; int(q_ref-q_meas) ; -w ; -qdot ]
%   K = [Kp | Ki | Kd],  K(rho) = K0 + K_lpv*rho.
% At rest (q_err = 0, w = 0, qdot = 0, q = q0) zero torque requires
%   Ki * xi0 = -Kp * [0; -q0]   (Ki is block diagonal AOCS/arm by design).

S = load(ctrlFile,'K0_opt','K_lpv_opt','T_GLOBAL');
K  = S.K0_opt.D + S.K_lpv_opt.D * rho0;
Kp = K(:,1:10);
Ki = K(:,11:20);

xi0 = -Ki \ (Kp * [zeros(3,1); -q0(:)]);

C.file      = ctrlFile;
C.K0_opt    = S.K0_opt;
C.K_lpv_opt = S.K_lpv_opt;
C.T_GLOBAL  = S.T_GLOBAL;
C.xi0_aocs  = xi0(1:3);
C.xi0_arm   = xi0(4:10);
C.condKi    = cond(Ki);
end
