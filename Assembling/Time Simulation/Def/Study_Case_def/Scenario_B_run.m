%% SCENARIO_B_RUN  Prepares ONE run of scenario B in the base workspace and opens
% RobotLPV_StudyCase_def, so the simulation can be started from Simulink (Run).
%
% Scenario B - failed latching of tile 4: the arm brings the tile to its
% slot, the latch does not engage, the arm backs off radially, waits,
% re-approaches and the latch engages. Peak joint deviation A_deg.
% Timeline after the nominal arrival on the slot (sc_ref_B, opt):
%   Tfail 10 s latch attempt | Tout 30 s back-off | Twait 30 s wait |
%   Tback 60 s re-approach   | Tpost 50 s nominal latching pause
% q_nom (and its mission time t_nom, so rho) stays still from the arrival
% to the end of the re-approach (130 s), then the latching pause goes on.
%
% Usage (from any folder, after the workspace setup):
%     sc_setup_workspace          % once per MATLAB session
%     Scenario_B_run              % then press Run in the model
% Change A_deg below to try another amplitude. After the run the logs are in
% 'out' (out.log_q, out.log_rho, out.log_tau_aocs, ...). Set OPEN_MODEL = false
% before calling it to prepare the workspace without opening the model.
%
% Variables read by the model (all set here):
%   Arm_angles       q_nom: nominal joint angles of the guidance [rad]
%   q_delta          delta: deviation added by the guidance (back-off) [rad]
%                    -> the arm controller follows q_ref = q_nom + delta
%   Arm_angles_time  t_nom: mission time of q_nom [s] -> rho = t_nom/T_GLOBAL
%   latch_enable     [time value]: 1 = the latch may engage
%   q_init           initial joint angles [rad]
%   xi0_aocs, xi0_arm, K0_opt, K_lpv_opt, T_GLOBAL   LPV controller
%   T_sim            stop time [s]
%   Tile1..7_Placement  1 = in the container, 3 = docked at the start

A_deg = 15;                 % peak joint deviation of the back-off [deg]
TILE  = 4;                  % tile carried in the window (tiles 1-3 already docked)
mdl   = 'RobotLPV_StudyCase_def';

%% Window of the nominal mission: grab of tile 4 -> arrival on its slot (+50 s)
W = sc_window(TILE, t_vec_slow, q_traj_slow, q_traj, 20, 50);

%% Guidance: q_ref = q_nom + delta; q_nom and t_nom stop during the recovery
[S, info] = sc_ref_B(W, A_deg, robot, T_GLOBAL_TRAJ);

Arm_angles.time = S.t(:);                       % q_nom
Arm_angles.signals.values = S.qnom.';
Arm_angles.signals.dimensions = 7;

q_delta.time = S.t(:);                          % delta (back-off and re-approach)
q_delta.signals.values = (S.qref - S.qnom).';
q_delta.signals.dimensions = 7;

Arm_angles_time.time = S.t(:);                  % t_nom (global mission time)
Arm_angles_time.signals.values = S.tnom(:);
Arm_angles_time.signals.dimensions = 1;

latch_enable = [S.latchT(:), S.latchV(:)];      % off from the approach to the re-arrival

%% Initial state and controller (bumpless start at rho(0) = t_nom(0)/T_GLOBAL)
q_init = S.qref(:,1);
ctrl = sc_controller(fullfile(SC.ctrDir,'K_10DOF_LPV_analytic4.mat'), ...
    S.tnom(1)/T_GLOBAL_TRAJ, q_init);
xi0_aocs  = ctrl.xi0_aocs;
xi0_arm   = ctrl.xi0_arm;
K0_opt    = ctrl.K0_opt;
K_lpv_opt = ctrl.K_lpv_opt;
T_GLOBAL  = ctrl.T_GLOBAL;

T_sim = S.Tsim;
for k = 1:7
    assignin('base', sprintf('Tile%d_Placement',k), W.placements(k));
end

%% Model
if ~exist(fullfile(SC.scDir,[mdl '.slx']),'file'), build_scenario_model; end
if ~exist('OPEN_MODEL','var') || OPEN_MODEL, open_system(mdl); end

fprintf(['Scenario B ready (A = %g deg): window %.1f s from mission time %.1f s, back-off %.2f m.\n' ...
    '  Arrival on the slot %.1f s, latch fails, back-off %.1f-%.1f s, re-arrival %.1f s.\n' ...
    '  rho stays at %.4f %% from %.1f s to %.1f s, then the latching pause goes on.\n' ...
    '  Press Run in %s.\n'], ...
    A_deg, T_sim, W.t0, info.backoff_m, W.tArrival, S.tBackoff(1), S.tBackoff(2), S.tReArrival, ...
    100*(W.t0 + W.tArrival)/T_GLOBAL, W.tArrival, S.tReArrival, mdl);
