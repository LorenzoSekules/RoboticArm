%% ANTENNA_SDT_TEST - import of the reflector FEM in SDTlib and Simulink integration test
%
% PURPOSE
%   Verify that the Nastran model written by antenna_fem.m can be used in
%   SDTlib exactly as the workshop prescribes, with the parent node P and
%   the 90 child nodes C:
%     A. import with Nastran2SDT_Nport (the function behind the block) and
%        cross-check of the imported data against the f06 checks
%        (mass, centre of gravity, frequencies, participation factors);
%     B. "constraint" test: the reflector clamped at P (m_P = 0) in a
%        Simulink model; its linearisation must give back the Nastran
%        frequencies and, at zero frequency, the exact static transport of
%        a load from a child node to P; then a TIME SIMULATION in Simulink
%        (step force on the top tile) checked against the linear model;
%     C. "test mass" test: the reflector mounted on a rigid 4 t body (the
%        bus, block "Multi port rigid free body"); at low frequency the
%        angular acceleration per unit torque must equal the inverse
%        inertia of the whole spacecraft computed by hand from the GPWG
%        data; response to a torque pulse on the bus.
%   Checks B and C would fail with wrong units (mm instead of m, t instead
%   of kg) or with a wrong parent/child numbering.
%
% ALGEBRAIC LOOP (important for the full simulator)
%   Bus and reflector both have a direct input -> output path: the free bus
%   turns the wrench it receives into an acceleration, the reflector turns
%   the acceleration of P into a reaction wrench (residual mass DPa0). Joined
%   in Simulink they form an algebraic loop. With 90 child nodes the loop
%   runs through the internal vector of the SDTlib block (6x90 + 18 = 558
%   signals) and Simulink solves it by finite differences at every step:
%   600 s of simulation did not finish in more than one hour. linmod solves
%   the loop exactly, so test C uses the linearised model of the Simulink
%   diagram for the time response. In the full simulator: keep only the
%   child nodes really needed in the time-domain block, or build the closed
%   loop once with linmod and simulate the resulting state-space model.
%
% INPUT : fem/antenna_30m.bdf, fem/antenna_30m_sdt.f06 (compact f06, see
%         antenna_fem.m Section 12), fem/antenna_30m_model.mat,
%         fem/antenna_30m_check.mat (antenna_fem_check.m)
% OUTPUT: simulink/antenna_sdt_clamped.slx, simulink/antenna_sdt_hub.slx,
%         figures/23_sdt_test.png, PASS / FAIL list
%
% SDTlib signal conventions (SDTlib documentation, "N ports Nastran body"):
%   motion vector (18) = [a (3); dw/dt (3); v (3); w (3); x (3); theta (3)]
%   wrench (6)         = [F (3); T (3)]
%   block ports (free = off, n children): inputs 1..n = wrench applied to
%   the body at C_i, input n+1 = motion vector of P; outputs 1..n = motion
%   vectors of C_i, output n+1 = wrench applied by the body to its parent.
%
% REQUIREMENTS: MATLAB/Simulink R2020b or later, Robust Control Toolbox
% (the SDTlib block uses an "Uncertain State Space" block), SDTlib V1.10.

clear; close all; clc;


%% 1. INPUTS
vlaDir   = fileparts(mfilename('fullpath'));
femDir   = fullfile(vlaDir, 'fem');
simDir   = fullfile(vlaDir, 'simulink');
figDir   = fullfile(vlaDir, 'figures');
sdtDir   = fullfile(vlaDir, '..', 'SDTLIB_V1_10_R2020b');
jobName  = 'antenna_30m';

nf       = 40;            % flexible modes used by SDTlib (<= modes in the f06)
xi       = 0.005;         % modal damping ratio (SPEC_FASE1: 0.5 %)

% test mass = rigid bus (SPEC_FASE1: 4 t), centre 1.5 m below P
mHub     = 4000;                       % [kg]
aHub     = 2.4;                        % side of the bus cube [m]
IHub     = mHub*aHub^2/6*eye(3);       % inertia at its centre [kg m^2]
OGHub    = [0; -1.5; 0];               % bus centre in the FEM frame (P = origin) [m]

% test B: step force on the top tile, along its normal, reflector clamped at P
Fstep    = 10;                         % [N]
tStep    = 1;                          % step time [s]
tSimB    = 300;                        % simulated time [s]
dtStep   = 0.005;                      % fixed integration step: RK4, highest mode ~5.3 Hz [s]
nDec     = 40;                         % outputs every nDec steps (0.2 s)

% test C: torque pulse on the bus
Tpulse   = [10; 0; 0];                 % torque about x, y, z [N m]
tOn      = [1, 3];                     % pulse start / end [s]
tSim     = 600;                        % simulated time [s]
simHubInSimulink = false;              % true: also run model C in Simulink (algebraic
tSimHubSimulink  = 2;                  %   loop, see header: very slow) for this many seconds

tolFreq  = 1e-4;          % relative error accepted on the frequencies
tolStat  = 1e-6;          % relative error accepted on the static transport
tolInert = 1e-3;          % relative error accepted on the inverse inertia
tolPos   = 1e-4;          % position error accepted [m]: the f06 prints 7 digits and the small-field
                          % GRID cards keep ~7 digits (about 2e-5 m on coordinates of ~30 m)


%% 2. SDTlib ON THE PATH AND FILES
addpath(sdtDir); addpath(genpath(fullfile(sdtDir, 'SDTfct')));
addpath(femDir);          % the SDTlib block looks for the .bdf/.f06 on the path
if ~exist(simDir, 'dir'), mkdir(simDir); end
if ~exist(figDir, 'dir'), mkdir(figDir); end
Mm = load(fullfile(femDir, [jobName '_model.mat']));
Ck = load(fullfile(femDir, [jobName '_check.mat']));
P_gp = Mm.P_gp;  C_gp = Mm.C_gp;  nC = numel(C_gp);
f06sdt = [jobName '_sdt'];        % names WITHOUT extension, as the block wants them
bdf    = jobName;
assert(isfile(fullfile(femDir, [f06sdt '.f06'])), 'Run antenna_fem.m first (compact f06 missing).');
res = struct('name', {}, 'status', {}, 'detail', {});


%% 3. TEST A - IMPORT AND CROSS-CHECK
% Nastran2SDT_Nport is the function called by the block mask. Its outputs
% are compared with what antenna_fem_check.m read from the full f06.
% The rigid-body mass matrix at P must split exactly into the part carried
% by the modes and the residual mass:  MO = LS' * LS + DPa0.

fprintf('==================== 3. TEST A: IMPORT ====================\n');
cd(femDir);
tA = tic;
[M, J, xcg, LS, omega, EV_C, zeta, DPa0, cdP, cdC, tauCP, flag] = ...
    Nastran2SDT_Nport([f06sdt '.f06'], [bdf '.bdf'], 'f', xi, P_gp, C_gp, nf);
cd(vlaDir);
fprintf('Nastran2SDT_Nport: %.1f s, flag %d, %d modes, %d child nodes\n', toc(tA), flag, numel(omega), size(EV_C, 3));
fprintf('Mass %.2f kg, CG (%.4f, %.4f, %.4f) m, f1 = %.5f Hz\n', M, xcg, omega(1)/2/pi);

errM   = abs(M - Ck.gpwg.mass)/Ck.gpwg.mass;
errG   = norm(xcg(:)' - Ck.gpwg.cg);
errW   = max(abs(omega(:)/2/pi - Ck.freq(1:nf))./Ck.freq(1:nf));
errMO  = norm(LS'*LS + DPa0 - Ck.gpwg.MO, 'fro')/norm(Ck.gpwg.MO, 'fro');
errC   = max(abs(cdC - Mm.tile.centre(2:end, :)), [], 'all');
res(end+1) = check('SDTlib import without error flag', flag == 0, sprintf('flag = %d', flag));
res(end+1) = check('Mass read by SDTlib = Nastran GPWG', errM < 1e-6, sprintf('%.2e relative', errM));
res(end+1) = check('CG read by SDTlib = Nastran GPWG', errG < tolPos, sprintf('%.2e m', errG));
res(end+1) = check('Frequencies read by SDTlib = f06 table', errW < 1e-6, sprintf('%.2e relative', errW));
res(end+1) = check('MO = LS''*LS + DPa0 (mass split at P)', errMO < 1e-4, sprintf('%.2e relative', errMO));
res(end+1) = check('Child coordinates = tile centres', errC < tolPos, sprintf('%.2e m', errC));
fprintf('Effective mass carried by %d modes: %.1f %% of the mass, %.1f / %.1f / %.1f %% of the inertia at P\n', ...
        nf, 100*trace(LS(:,1:3)'*LS(:,1:3))/trace(Ck.gpwg.MO(1:3,1:3)), ...
        100*diag(LS(:,4:6)'*LS(:,4:6))./diag(Ck.gpwg.MO(4:6,4:6)));


%% 4. SIMULINK MODELS
% Both models use the library block "N ports Nastran (free) body" with
% free = off (P is driven by its parent), the compact f06 and all 90 child
% nodes. Uncertainties are switched off (0 %).

sdtBlock = 'SDTlibV1/6 dof bodies/ N ports Nastran (free) body';
hubBlock = 'SDTlibV1/6 dof bodies/Multi port rigid free body';
load_system('SDTlibV1');
blkPar = {'fbdf', ['''' bdf ''''], 'ff06', ['''' f06sdt ''''], 'P_gp', num2str(P_gp), ...
          'C_gp', sprintf('(%d:%d)''', C_gp(1), C_gp(end)), 'nf', num2str(nf), 'Xi', num2str(xi), ...
          'free', 'off', 'uw_var', '0', 'Nflex_w', '0', 'uls_var', '0', 'Nflex_LP', '0', ...
          'uev_var', '0', 'Nflex_EV', '0'};
iTop = find(C_gp == C_gp(end));        % child used for the load in test B (tile 91, top)

% ---- model B: reflector clamped at P
mdlB = 'antenna_sdt_clamped';
if bdIsLoaded(mdlB), close_system(mdlB, 0); end
new_system(mdlB);
h = 120 + 14*nC;
add_block(sdtBlock, [mdlB '/Reflector'], 'Position', [400 60 560 60 + h], blkPar{:});
add_block('simulink/Sources/Constant', [mdlB '/zero W'], 'Value', 'zeros(6,1)', 'Position', [200 60 260 90]);
add_block('simulink/Sources/Constant', [mdlB '/clamp m_P = 0'], 'Value', 'zeros(18,1)', ...
          'Position', [180 h + 20 260 h + 50]);
add_block('simulink/Sources/In1', [mdlB '/W_top'], 'Position', [200 120 230 134], 'PortDimensions', '6');
add_block('simulink/Sinks/Out1', [mdlB '/m_top'], 'Position', [700 120 730 134]);
add_block('simulink/Sinks/Out1', [mdlB '/W_P'], 'Position', [700 h + 30 730 h + 44]);
pr = get_param([mdlB '/Reflector'], 'PortHandles');
assert(numel(pr.Inport) == nC + 1 && numel(pr.Outport) == nC + 1, 'Unexpected number of block ports.');
pz = get_param([mdlB '/zero W'], 'PortHandles');
for i = 1:nC
    if i == iTop
        wire(mdlB, 'W_top', 1, pr.Inport(i));
    else
        add_line(mdlB, pz.Outport(1), pr.Inport(i), 'autorouting', 'on');
    end
end
wire(mdlB, 'clamp m_P = 0', 1, pr.Inport(nC + 1));
wire(mdlB, pr.Outport(iTop), 'm_top', 1);
wire(mdlB, pr.Outport(nC + 1), 'W_P', 1);
add_terminators(mdlB, pr.Outport, [iTop, nC + 1]);
set_param(mdlB, 'StopTime', num2str(tSimB), 'SolverType', 'Fixed-step', 'Solver', 'ode4', ...
          'FixedStep', num2str(dtStep), 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', ...
          'SaveTime', 'on', 'Decimation', num2str(nDec), 'LoadExternalInput', 'on', 'ExternalInput', '[tInB, uInB]');
save_system(mdlB, fullfile(simDir, [mdlB '.slx']));

% ---- model C: reflector on the rigid bus (test mass), torque on the bus
mdlC = 'antenna_sdt_hub';
if bdIsLoaded(mdlC), close_system(mdlC, 0); end
new_system(mdlC);
add_block(sdtBlock, [mdlC '/Reflector'], 'Position', [500 60 660 60 + h], blkPar{:});
add_block(hubBlock, [mdlC '/Bus 4 t'], 'Position', [250 h/2 - 40 360 h/2 + 60], ...
          'm', num2str(mHub), 'Ig', mat2str(IHub), 'OG', mat2str(OGHub), 'n', '2', ...
          'OP1', mat2str(OGHub), 'OP2', '[0;0;0]');
add_block('simulink/Sources/In1', [mdlC '/W_bus'], 'Position', [100 h/2 - 30 130 h/2 - 16], 'PortDimensions', '6');
add_block('simulink/Sources/Constant', [mdlC '/zero W'], 'Value', 'zeros(6,1)', 'Position', [380 60 440 90]);
add_block('simulink/Sinks/Out1', [mdlC '/m_bus'], 'Position', [100 h/2 + 40 130 h/2 + 54]);
add_block('simulink/Signal Routing/Mux', [mdlC '/Mux C'], 'Inputs', num2str(nC), ...
          'Position', [760 60 770 60 + h]);
add_block('simulink/Sinks/To Workspace', [mdlC '/m_C'], 'VariableName', 'mC', 'SaveFormat', 'Array', ...
          'Position', [820 h/2 + 40 880 h/2 + 70]);
ph = get_param([mdlC '/Bus 4 t'], 'PortHandles');
assert(numel(ph.Inport) == 2 && numel(ph.Outport) == 2, 'Unexpected ports on the rigid body block.');
pr = get_param([mdlC '/Reflector'], 'PortHandles');
pz = get_param([mdlC '/zero W'], 'PortHandles');
pm = get_param([mdlC '/Mux C'], 'PortHandles');
for i = 1:nC
    add_line(mdlC, pz.Outport(1), pr.Inport(i), 'autorouting', 'on');
    add_line(mdlC, pr.Outport(i), pm.Inport(i), 'autorouting', 'on');
end
wire(mdlC, 'W_bus', 1, ph.Inport(1));                 % torque on the bus
wire(mdlC, ph.Outport(1), 'm_bus', 1);                % motion of the bus centre
add_line(mdlC, ph.Outport(2), pr.Inport(nC + 1), 'autorouting', 'on');    % bus moves P
add_line(mdlC, pr.Outport(nC + 1), ph.Inport(2), 'autorouting', 'on');    % reflector reacts on the bus
wire(mdlC, pm.Outport(1), 'm_C', 1);
% fixed step (highest mode ~5.3 Hz -> period ~0.19 s; RK4 with dtStep = 0.005 s),
% outputs and To Workspace decimated to the same instants (only used if
% simHubInSimulink = true, see the header about the algebraic loop)
set_param(mdlC, 'StopTime', num2str(tSim), 'SolverType', 'Fixed-step', 'Solver', 'ode4', ...
          'FixedStep', num2str(dtStep), 'SaveOutput', 'on', 'OutputSaveName', 'yout', 'SaveFormat', 'Array', ...
          'SaveTime', 'on', 'Decimation', num2str(nDec), 'LoadExternalInput', 'on', 'ExternalInput', '[tIn, uIn]');
set_param([mdlC '/m_C'], 'Decimation', num2str(nDec));
set_param(mdlC, 'AlgebraicLoopMsg', 'none');        % bus <-> reflector loop is expected (see header)
save_system(mdlC, fullfile(simDir, [mdlC '.slx']));
fprintf('\nSimulink models written in %s: %s.slx, %s.slx\n', simDir, mdlB, mdlC);


%% 5. TEST B - CLAMPED REFLECTOR (constraint)
% Linearisation of model B (inputs: wrench on the top tile; outputs: motion
% of the top tile and reaction wrench at P).
%   * poles: wn = Nastran omega, damping = xi;
%   * zero frequency: the reaction at P must be the load transported from
%     the top tile to P,  W_P = tau_CP' * W_top  (exact statics).
% Then a time simulation in Simulink (fixed-step RK4): step force along the
% normal of the top tile. There is no algebraic loop (m_P is a constant), so
% the run is fast; it must match the response of the linearised model.

fprintf('\n==================== 5. TEST B: CLAMPED AT P ====================\n');
nrmTop = Mm.tile.normal(Mm.tile.id == C_gp(iTop), :);
tInB = [0; tStep - 1e-6; tStep; tSimB];
uInB = [zeros(2, 6); repmat([Fstep*nrmTop, 0 0 0], 2, 1)];
tB = tic;
[a, b, c, d] = linmod(mdlB);
fprintf('linmod: %.1f s, %d states, %d inputs, %d outputs\n', toc(tB), size(a, 1), size(b, 2), size(c, 1));
p  = eig(a);
p  = p(imag(p) > 0);
[wn, iS] = sort(abs(p));  zt = -real(p(iS))./wn;
errWn = max(abs(wn - omega(1:nf))./omega(1:nf));
errZt = max(abs(zt - xi));
G0 = d(19:24, :) - c(19:24, :)*(a\b);              % static gain W_top -> W_P
T0 = tauCP(:, :, iTop)';
errS = norm(G0 - T0, 'fro')/norm(T0, 'fro');
fprintf('Poles: %d pairs, max frequency error %.2e, max damping error %.2e\n', numel(wn), errWn, errZt);
fprintf('Static transport top tile -> P: |G0 - tau_CP''| / |tau_CP''| = %.2e\n', errS);
fprintf('  lever arm P -> top tile used by SDTlib: (%.3f, %.3f, %.3f) m\n', cdC(iTop, :) - cdP);
res(end+1) = check('Clamped model: Simulink compiles and linearises', ~isempty(a), sprintf('%d states', size(a, 1)));
res(end+1) = check('Clamped model: poles = Nastran frequencies', errWn < tolFreq, sprintf('%.2e relative', errWn));
res(end+1) = check('Clamped model: modal damping = xi', errZt < 1e-6, sprintf('%.2e', errZt));
res(end+1) = check('Clamped model: static reaction at P exact', errS < tolStat, sprintf('%.2e relative', errS));

% time simulation in Simulink
tS = tic;
soB = sim(mdlB, 'ReturnWorkspaceOutputs', 'on', 'SrcWorkspace', 'current');
fprintf('sim (Simulink, RK4 %.3f s): %.0f s simulated in %.1f s\n', dtStep, tSimB, toc(tS));
tB_  = soB.tout;  yB = soB.yout;                   % [m_top (18), W_P (6)]
assert(all(isfinite(yB), 'all'), 'Non-finite results in the simulation of model B.');
wTopSim = yB(:, 13:15)*nrmTop';                     % displacement of the top tile along its normal
tF   = (0:dtStep:tSimB)';                         % fine grid for the linear model
yLin = interp1(tF, lsim(ss(a, b, c, d), interp1(tInB, uInB, tF, 'previous'), tF), tB_);
wTopLin = yLin(:, 13:15)*nrmTop';
wTopStat = (d(13:15, :) - c(13:15, :)*(a\b))*uInB(end, :)'; wTopStat = nrmTop*wTopStat;
errT = max(abs(wTopSim - wTopLin))/max(abs(wTopLin));
fprintf('Top tile, displacement along its normal: static %.3f mm, peak %.3f mm; Simulink vs linear model %.2e\n', ...
        1e3*wTopStat, 1e3*max(abs(wTopSim)), errT);
res(end+1) = check('Clamped model: time simulation in Simulink runs', true, sprintf('%d samples', numel(tB_)));
res(end+1) = check('Clamped model: Simulink = linearised model', errT < 1e-3, sprintf('%.2e relative', errT));


%% 6. TEST C - REFLECTOR ON THE TEST MASS (rigid bus)
% Free spacecraft = bus + reflector. A pure torque on the bus makes the
% whole spacecraft rotate about its centre of gravity: at low frequency the
% angular acceleration of the bus per unit torque is inv(I_sys), with I_sys
% the inertia of bus + reflector about the common CG (hand computation from
% the GPWG of Nastran, parallel-axis theorem). The response to a torque
% pulse is computed with the linearised Simulink diagram (algebraic loop
% solved exactly, see header) and must conserve the angular momentum.

fprintf('\n==================== 6. TEST C: TEST MASS ====================\n');
% hand computation
mSys  = mHub + M;
cgSys = (mHub*OGHub(:)' + M*xcg(:)')/mSys;
Isys  = IHub + mHub*pa(OGHub(:)' - cgSys) + Ck.gpwg.I_cg + M*pa(xcg(:)' - cgSys);
fprintf('Spacecraft: %.0f kg, CG (%.3f, %.3f, %.3f) m, Ixx %.4g  Iyy %.4g  Izz %.4g  Iyz %.4g kg m^2\n', ...
        mSys, cgSys, Isys(1,1), Isys(2,2), Isys(3,3), Isys(2,3));
% torque pulse on the bus (root input of the model, also read by linmod)
tIn = [0; tOn(1) - 1e-6; tOn(1); tOn(2); tOn(2) + 1e-6; tSim];
uIn = [zeros(2, 6); repmat([0 0 0 Tpulse'], 2, 1); zeros(2, 6)];
% linearisation: torque on the bus (inputs 4:6) -> angular acceleration of the bus (outputs 4:6)
tC = tic;
[a, b, c, d] = linmod(mdlC);
fprintf('linmod: %.1f s, %d states\n', toc(tC), size(a, 1));
sLow = 1i*1e-4*omega(1);
Gl   = c(4:6, :)*((sLow*eye(size(a)) - a)\b(:, 4:6)) + d(4:6, 4:6);
errI = norm(real(Gl) - inv(Isys), 'fro')/norm(inv(Isys), 'fro');
pF   = eig(a);  pF = sort(abs(pF(imag(pF) > 0)));
fprintf('Low-frequency gain torque -> angular acceleration vs inv(I_sys): %.2e relative\n', errI);
fprintf('First free-free frequencies (bus + reflector): %s Hz\n', mat2str(pF(1:4)'/2/pi, 4));
res(end+1) = check('Test mass: Simulink compiles and linearises', ~isempty(a), sprintf('%d states', size(a, 1)));
res(end+1) = check('Test mass: rigid inertia of the spacecraft', errI < tolInert, sprintf('%.2e relative', errI));
res(end+1) = check('Test mass: free-free modes above the clamped ones', pF(1) > omega(1), ...
                   sprintf('%.4f Hz vs %.4f Hz clamped', pF(1)/2/pi, omega(1)/2/pi), 'WARN');

% response to the torque pulse (state-space model of the Simulink diagram)
t    = (0:0.02:tSim)';
u    = interp1(tIn, uIn, t, 'linear');
yBus = lsim(ss(a, b, c, d), u, t);                  % motion vector of the bus centre (18)
H     = Tpulse*diff(tOn);                           % angular momentum given [N m s]
wRig  = Isys\H;                                     % rigid rotation rate after the pulse
late  = t > tOn(2) + 10;
wMean = trapz(t(late), yBus(late, 10:12))/(t(end) - t(find(late, 1)));
errH  = norm(wMean(:) - wRig)/norm(wRig);
fprintf('Bus angular rate after the pulse: mean (%.3e, %.3e, %.3e) rad/s, rigid H/I_sys (%.3e, %.3e, %.3e)\n', ...
        wMean, wRig);
res(end+1) = check('Test mass: angular momentum after the pulse', errH < 0.05, ...
                   sprintf('mean rate %.2f %% from H/I_sys', 100*errH), 'WARN');

if simHubInSimulink                                 % optional: Simulink run with the algebraic loop
    set_param(mdlC, 'StopTime', num2str(tSimHubSimulink));   %#ok<UNRCH> (switched off by default)
    tS = tic;
    sim(mdlC, 'ReturnWorkspaceOutputs', 'on', 'SrcWorkspace', 'current');
    fprintf('sim of model C in Simulink: %.1f s simulated in %.1f s (algebraic loop)\n', tSimHubSimulink, toc(tS));
    set_param(mdlC, 'StopTime', num2str(tSim));
end


%% 7. FIGURE
cG1 = [44 95 45]/255; cOr = [180 83 9]/255; cGr = [107 114 128]/255;
f = figure('Color', 'w', 'Units', 'pixels', 'Position', [40 40 1500 520]);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('SDTlib integration test: reflector with %d modes, \\xi = %.1f %%, parent P = grid %d, %d children', ...
      nf, 100*xi, P_gp, nC), 'FontWeight', 'bold');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
plot(ax, tB_, 1e3*wTopSim, '-', 'Color', cG1, 'LineWidth', 1.5);
plot(ax, tB_(1:5:end), 1e3*wTopLin(1:5:end), 'o', 'Color', cOr, 'MarkerSize', 3);
yline(ax, 1e3*wTopStat, '--', 'static', 'Color', cGr, 'LineWidth', 1);
xlabel(ax, 'time [s]'); ylabel(ax, 'top tile displacement along its normal [mm]');
legend(ax, {'Simulink (SDTlib block, RK4)', 'linearised model'}, 'Location', 'southeast');
title(ax, sprintf('(a) Clamped at P: step force %.0f N on tile %d', Fstep, C_gp(iTop)));
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
plot(ax, t, 1e3*yBus(:, 16), '-', 'Color', cG1, 'LineWidth', 1.5);
plot(ax, t, 1e3*(wRig(1)*(t - mean(tOn))).*(t > tOn(2)), '--', 'Color', cGr, 'LineWidth', 1);
xlabel(ax, 'time [s]'); ylabel(ax, 'bus rotation about x [mrad]');
legend(ax, {'bus + flexible reflector', 'rigid spacecraft, H / I_{sys}'}, 'Location', 'northwest');
title(ax, sprintf('(b) On a %.0f t bus: torque pulse %.0f N m for %.0f s about x', mHub/1e3, norm(Tpulse), diff(tOn)));
exportgraphics(f, fullfile(figDir, '23_sdt_test.png'), 'Resolution', 200);


%% 8. SUMMARY
fprintf('\n==================== 8. SUMMARY ====================\n');
for i = 1:numel(res)
    fprintf('  [%-4s] %-50s %s\n', res(i).status, res(i).name, res(i).detail);
end
fprintf('%d checks: %d FAIL, %d WARN.\n', numel(res), nnz(strcmp({res.status}, 'FAIL')), ...
        nnz(strcmp({res.status}, 'WARN')));
fprintf(['To use the reflector in another model: block "%s",\n' ...
         '  .bdf = ''%s'', .f06 = ''%s'', P = %d, C = (%d:%d)'', with %s on the path.\n'], ...
        sdtBlock, bdf, f06sdt, P_gp, C_gp(1), C_gp(end), femDir);


%% ========================================================================
%  LOCAL FUNCTIONS
%  ========================================================================

function r = check(name, ok, detail, levelIfBad)
if nargin < 4, levelIfBad = 'FAIL'; end
if ok, st = 'PASS'; else, st = levelIfBad; end
r = struct('name', name, 'status', st, 'detail', detail);
end


function I = pa(r)
% Parallel-axis term for a unit mass at r: |r|^2 I - r r'.
I = (r*r')*eye(3) - r'*r;
end


function wire(mdl, src, srcPort, dst, dstPort)
% Line between a block port and another: blocks are given by name (with a
% port number) or directly by a port handle.
if ischar(src), ph = get_param([mdl '/' src], 'PortHandles'); src = ph.Outport(srcPort);
else, dstPort = dst; dst = srcPort; end
if ischar(dst), ph = get_param([mdl '/' dst], 'PortHandles'); dst = ph.Inport(dstPort); end
add_line(mdl, src, dst, 'autorouting', 'on');
end


function add_terminators(mdl, outPorts, used)
% Terminate the block outputs that are not used (no unconnected-port warnings).
for i = setdiff(1:numel(outPorts), used)
    pos = get_param(outPorts(i), 'Position');
    blk = sprintf('%s/Term%d', mdl, i);
    add_block('simulink/Sinks/Terminator', blk, 'Position', [pos(1) + 30, pos(2) - 5, pos(1) + 40, pos(2) + 5]);
    tp = get_param(blk, 'PortHandles');
    add_line(mdl, outPorts(i), tp.Inport(1));
end
end
