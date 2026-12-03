%% ANTENNA_RUN_ALL - run the whole VLA reflector chain after editing antenna_params.m
%
%   1. antenna_1_geometry.m   tiling and curved tiles          (~10 s)
%   2. antenna_2_fem.m        FEM, Nastran SOL 103             (~40 s, licence / VPN needed)
%   3. antenna_3_check.m      sanity checks of the f06         (~10 s)
%   4. antenna_4_sdtlib.m     SDTlib import, Simulink tests    (~7 min)
%
% Each step can also be run on its own: it reads antenna_params.m and the
% files written by the previous step. Choose below which steps to run.

clear; close all; clc;

runStep = [true, false, false, false];          % steps 1..4

here  = fileparts(mfilename('fullpath'));
steps = {'antenna_1_geometry.m', 'antenna_2_fem.m', 'antenna_3_check.m', 'antenna_4_sdtlib.m'};
tAll  = tic;
for i = find(runStep)
    fprintf('\n\n######################## STEP %d: %s ########################\n\n', i, steps{i});
    tStep = tic;
    run_step(fullfile(here, steps{i}));
    fprintf('\n---- step %d done in %.0f s\n', i, toc(tStep));
end
fprintf('\nChain completed in %.1f min. Figures in %s\n', toc(tAll)/60, fullfile(here, 'figures'));


function run_step(file)
% Each step starts with "clear": running it inside this function keeps the
% loop variables of the main script safe.
run(file);
end
