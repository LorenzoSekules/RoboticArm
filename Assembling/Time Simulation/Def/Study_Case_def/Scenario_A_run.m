%% SCENARIO_A_RUN  Prepares ONE run of scenario A in the base workspace and opens
% RobotLPV_StudyCase_def, so the simulation can be started from Simulink (Run).
%
% Scenario A - null-space reconfiguration: during the transport of tile 4
% the arm uses its 7th DOF to move the elbow away from a keep-out zone (KOZ)
% while the end-effector follows the nominal path. Peak joint deviation A_deg.
%
% Usage (from any folder, after the workspace setup):
%     sc_setup_workspace          % once per MATLAB session
%     Scenario_A_run              % then press Run in the model
% Change A_deg below to try another amplitude. After the run the logs are in
% 'out' (out.log_q, out.log_rho, out.log_tau_aocs, ...). Set OPEN_MODEL = false
% before calling it to prepare the workspace without opening the model.
%
% Variables read by the model (all set here):
%   Arm_angles       q_nom: nominal joint angles of the guidance [rad]
%   q_delta          delta: deviation added by the guidance [rad]
%                    -> the arm controller follows q_ref = q_nom + delta
%   Arm_angles_time  t_nom: mission time of q_nom [s] -> rho = t_nom/T_GLOBAL
%   latch_enable     [time value]: 1 = the latch may engage
%   q_init           initial joint angles [rad]
%   xi0_aocs, xi0_arm, K0_opt, K_lpv_opt, T_GLOBAL   LPV controller
%   T_sim            stop time [s]
%   Tile1..7_Placement  1 = in the container, 3 = docked at the start

A_deg = 15;                 % peak joint deviation of the reconfiguration [deg]
TILE  = 4;                  % tile carried in the window (tiles 1-3 already docked)
mdl   = 'RobotLPV_StudyCase_def';

%% Window of the nominal mission: grab of tile 4 -> arrival on its slot (+50 s)
W = sc_window(TILE, t_vec_slow, q_traj_slow, q_traj, 20, 50);

%% Keep-out zone (same sizing as run_study_cases: cleared by the 15 deg self-motion)
A_KOZ = 15; KOZ_R = 0.20;
kozTiles.points = [3.8 0 -2.95; 3.8+sqrt(3) 0 -2.95; 3.8+sqrt(3)/2 -1.5 -2.95].';
qKoz = sc_ref_A(W, A_KOZ, robot, kozTiles);
koz  = sc_koz_A(W, qKoz, robot, KOZ_R);

%% Guidance: q_ref = q_nom + delta, q_nom never stops -> t_nom = t0 + t
[qref, info] = sc_ref_A(W, A_deg, robot, koz);

Arm_angles.time = W.t(:);                       % q_nom
Arm_angles.signals.values = W.q.';
Arm_angles.signals.dimensions = 7;

q_delta.time = W.t(:);                          % delta
q_delta.signals.values = (qref - W.q).';
q_delta.signals.dimensions = 7;

Arm_angles_time.time = W.t(:);                  % t_nom (global mission time)
Arm_angles_time.signals.values = W.t0 + W.t(:);
Arm_angles_time.signals.dimensions = 1;

latch_enable = [0 1; 1e6 1];                    % latch always enabled

%% Initial state and controller (bumpless start at rho(0) = t_nom(0)/T_GLOBAL)
q_init = qref(:,1);
ctrl = sc_controller(fullfile(SC.ctrDir,'K_10DOF_LPV_analytic4.mat'), ...
    Arm_angles_time.signals.values(1)/T_GLOBAL_TRAJ, q_init);
xi0_aocs  = ctrl.xi0_aocs;
xi0_arm   = ctrl.xi0_arm;
K0_opt    = ctrl.K0_opt;
K_lpv_opt = ctrl.K_lpv_opt;
T_GLOBAL  = ctrl.T_GLOBAL;

T_sim = W.t(end);
for k = 1:7
    assignin('base', sprintf('Tile%d_Placement',k), W.placements(k));
end

%% Model
if ~exist(fullfile(SC.scDir,[mdl '.slx']),'file'), build_scenario_model; end
if ~exist('OPEN_MODEL','var') || OPEN_MODEL, open_system(mdl); end

fprintf(['Scenario A ready (A = %g deg): window %.1f s from mission time %.1f s, rho(0) = %.4f %%.\n' ...
    '  Reconfiguration during the transport, peak |delta| = %.2f deg; KOZ radius %.2f m.\n' ...
    '  Nominal arrival on the slot at %.1f s. Press Run in %s.\n'], ...
    A_deg, T_sim, W.t0, 100*W.t0/T_GLOBAL, rad2deg(max(abs(q_delta.signals.values(:)))), ...
    koz.radius, W.tArrival, mdl);
