%% DEF_SETUP_WORKSPACE  Base-workspace setup for Def/RobotLPV_def.slx (point 3).
% Loads the nominal physical data (uncertainty toggles OFF), the nominal
% assembly plan (slow_down_long -> Arm_angles = q_nom, the guidance) with
% its mission time (Arm_angles_time = t_nom, rho = t_nom/T_GLOBAL), the
% latch constants, PROG (def_progress_params) and the LPV controller.
%
% Usage (once per MATLAB session, ~1 minute for the SDTlib boom import):
%     cd('...\Time Simulation\Def'); def_setup_workspace
%     build_def_model            % only if RobotLPV.slx changed
%     out = sim('RobotLPV_def');
%
% The previous models and scripts (RobotLPV.slx, Study_Case/) are untouched
% and keep their own setup scripts.

DEF.root    = 'C:\Users\l.sekules\Documents\PhD\Previous projects\Ricardo\Assembling';
DEF.dir     = fullfile(DEF.root,'Time Simulation','Def');
DEF.ctrFile = fullfile(DEF.root,'Control','Less_Unc','K_10DOF_LPV_analytic4.mat');

addpath(fullfile(DEF.root,'Trajectory Definition'));
addpath(fullfile(DEF.root,'Control','Less_Unc'));
addpath(fullfile(DEF.root,'Patran'));                          % boom.f06 / boom.bdf
addpath('C:\Users\l.sekules\Documents\PhD\Simulink blocks');   % My_Kinematics_Library
sdtDir = fullfile(DEF.root,'SDTLIB_V1_10_R2020b');
addpath(sdtDir); addpath(genpath(fullfile(sdtDir,'SDTfct')));
addpath(DEF.dir);                                              % first on the path

%% Nominal physical data (uncertainties OFF)
UNC_MAIN_BODY = true; UNC_CONTAINER = false; UNC_BRICK = false;
UNC_ROBOT_LINKS = false; UNC_TILE = false; UNC_BOOM = true; UNC_JOINTS = true;
q_nominale = zeros(7,1);
Data_sat_LPV_analytic;

%% Nominal assembly plan
clear lines   % a variable 'lines' left by the boom import shadows lines()
figVis = get(0,'DefaultFigureVisible');
set(0,'DefaultFigureVisible','off');
slow_down_long;            % -> q_traj, t_vec_slow, q_traj_slow, ...
close all;
set(0,'DefaultFigureVisible',figVis);

%% Point 3: latches and mission time of the guidance
def_latch_params;
PROG = def_progress_params(t_vec_slow, q_traj_slow, q_traj);
% t_nom: instant of the theoretical mission of each q_nom sample. In the
% nominal mission the guidance never holds q_nom, so t_nom = t.
Arm_angles_time.time = Arm_angles.time(:);
Arm_angles_time.signals.values = Arm_angles.time(:) - Arm_angles.time(1);
Arm_angles_time.signals.dimensions = 1;

%% LPV controller (+-15 deg joint uncertainty)
load(DEF.ctrFile,'K0_opt','K_lpv_opt','T_GLOBAL');
if abs(T_GLOBAL - PROG.T_plan) > 1e-6
    warning('def_setup_workspace: controller T_GLOBAL (%.2f s) differs from the plan length (%.2f s).', ...
        T_GLOBAL, PROG.T_plan);
end
fprintf(['def_setup_workspace: plan %.2f s; latching pauses end at %s s;\n' ...
    '  latch K_force %.4g N/m, K_torque %.4g Nm/rad; controller %s.\n'], ...
    PROG.T_plan, mat2str(round(PROG.tauHold,1)), K_latch_force, K_latch_torque, ...
    'K_10DOF_LPV_analytic4');
