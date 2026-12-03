%% SC_SETUP_WORKSPACE  Base-workspace setup for the point-3 study-case model
% RobotLPV_StudyCase_def.slx (latches on the tile edges, rho = t_nom/T_GLOBAL
% with t_nom the mission time of the guidance, From Workspace Arm_angles_time).
% Same as Study_Case/sc_setup_workspace.m plus the latch constants and the
% scheduler data (PROG). This folder and Def/ go first on the path and the
% old Study_Case folder is removed from it, since the helper functions have
% the same names. To go back to the old study case just run
% Study_Case/sc_setup_workspace (it puts its own folder first again).
%
% Run once per MATLAB session (about 1 minute: SDTlib import of the boom).

SC.root   = 'C:\Users\l.sekules\Documents\PhD\Previous projects\Ricardo\Assembling';
SC.defDir = fullfile(SC.root,'Time Simulation','Def');
SC.scDir  = fullfile(SC.defDir,'Study_Case_def');
SC.ctrDir = fullfile(SC.root,'Control','Less_Unc');

oldSc = fullfile(SC.root,'Time Simulation','Study_Case');
if contains([pathsep path pathsep],[pathsep oldSc pathsep]), rmpath(oldSc); end
addpath(fullfile(SC.root,'Trajectory Definition'));
addpath(SC.ctrDir);
addpath(fullfile(SC.root,'Patran'));                          % boom.f06 / boom.bdf
addpath('C:\Users\l.sekules\Documents\PhD\Simulink blocks');   % My_Kinematics_Library
sdtDir = fullfile(SC.root,'SDTLIB_V1_10_R2020b');
addpath(sdtDir); addpath(genpath(fullfile(sdtDir,'SDTfct')));
addpath(SC.defDir);
addpath(SC.scDir);                                             % first on the path

%% Nominal physical data (same script used by LPV_def.m, uncertainties OFF)
UNC_MAIN_BODY = false; UNC_CONTAINER = false; UNC_BRICK = false;
UNC_ROBOT_LINKS = false; UNC_TILE = false; UNC_BOOM = false; UNC_JOINTS = false;
q_nominale = zeros(7,1); %#ok<NASGU>  (only used when UNC_JOINTS = false)
Data_sat_LPV_analytic;

%% Nominal assembly timeline (identical to the one used by LPV_def.m)
clear lines   % a variable 'lines' left by the boom import shadows lines() used in slow_down_long
figVis = get(0,'DefaultFigureVisible');
set(0,'DefaultFigureVisible','off');
slow_down_long;            % -> q_traj, t_vec_slow, q_traj_slow, qd_traj_slow, ...
close all;
set(0,'DefaultFigureVisible',figVis);

T_GLOBAL_TRAJ = t_vec_slow(end) - t_vec_slow(1);

%% Point 3: latch constants and mission data
def_latch_params;
PROG = def_progress_params(t_vec_slow, q_traj_slow, q_traj);
% (Arm_angles, q_delta and Arm_angles_time are set per run by sc_simulate)

fprintf('sc_setup_workspace (def): nominal timeline %.2f s, %d samples; latching pauses end at %s s.\n', ...
    T_GLOBAL_TRAJ, numel(t_vec_slow), mat2str(round(PROG.tauHold,1)));
