%% SC_SETUP_WORKSPACE  Common base-workspace setup for the study-case model.
% Loads the nominal physical data used by RobotLPV.slx (all uncertainty
% toggles OFF -> numeric *_SIM values), rebuilds the nominal assembly
% timeline exactly as slow_down_long.m does, and leaves in the base
% workspace everything the reduced model RobotLPV_StudyCase.slx needs
% except the per-run variables (set by sc_simulate via SimulationInput).
%
% Run once per MATLAB session (about 1 minute: SDTlib import of the boom).

SC.root   = 'C:\Users\l.sekules\Documents\PhD\Previous projects\Ricardo\Assembling';
SC.scDir  = fullfile(SC.root,'Time Simulation','Study_Case');
SC.ctrDir = fullfile(SC.root,'Control','Less_Unc');

addpath(SC.scDir);
addpath(fullfile(SC.root,'Trajectory Definition'));
addpath(SC.ctrDir);
addpath(fullfile(SC.root,'Patran'));                          % boom.f06 / boom.bdf
addpath('C:\Users\l.sekules\Documents\PhD\Simulink blocks');   % My_Kinematics_Library
sdtDir = fullfile(SC.root,'SDTLIB_V1_10_R2020b');
addpath(sdtDir); addpath(genpath(fullfile(sdtDir,'SDTfct')));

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
fprintf('sc_setup_workspace: nominal timeline %.2f s, %d samples.\n', ...
    T_GLOBAL_TRAJ, numel(t_vec_slow));
