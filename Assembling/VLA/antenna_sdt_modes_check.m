%% ANTENNA_SDT_MODES_CHECK - poles and mass of the SDTlib reflector, clamped and free (optional)
%
% PURPOSE
%   Check that the SDTlib model of the reflector reproduces Nastran, in the
%   two ways the "N ports Nastran body" block can be used:
%
%   1. CLAMPED (free = off, simulink/<job>_sdt_pure.slx if present)
%      Input: motion of P (18), output: wrench at P (6). P is driven, so the
%      model has NO rigid-body mode: its 40 pole pairs must be the Nastran
%      frequencies of the reflector clamped at P (SOL 103 of step 2), and the
%      static gain from the acceleration of P to the wrench must be minus the
%      rigid-body mass matrix MO at P (Nastran GPWG).
%
%   2. FREE (free = on, simulink/<job>_sdt_free.slx)
%      Input: wrench at P (6), output: motion of P (18). The block inverts the
%      P channel and adds 12 integrators: 6 RIGID-BODY MODES (12 poles at 0).
%      Its flexible poles are the FREE-FREE frequencies, higher than the
%      clamped ones: they are compared with a Nastran SOL 103 run without any
%      constraint (written here from the deck of step 2). At low frequency the
%      acceleration per unit wrench must be inv(MO).
%
%   The free model is rebuilt from the clamped modes plus the residual mass
%   (Craig-Bampton with one interface node): its lowest free-free modes are
%   accurate, the highest ones are affected by the truncation to nModes
%   clamped modes (the last one is not physical). Rule of thumb: free-free
%   modes are good up to ~60 % of the highest clamped mode kept.
%
% Needs: Simulink Control Design (linearize), Robust Control (SDTlib block),
% Nastran licence (VPN). About 8 minutes (the free block takes ~3 min to
% initialise and ~3 min to linearise).
% OUTPUT: figure 27, PASS/FAIL list, fem/verification/free_free/

clear;
addpath(fileparts(mfilename('fullpath')));
p   = antenna_params();
job = p.analysis.jobName;
addpath(p.dir.sdtlib);  addpath(genpath(fullfile(p.dir.sdtlib, 'SDTfct')));
addpath(p.dir.fem);  addpath(p.dir.simulink);
Ck  = load(fullfile(p.dir.fem, [job '_check.mat']));          % Nastran clamped: freq, GPWG
MO  = Ck.gpwg.MO;
nf  = p.sdt.nModes;
res = struct('name', {}, 'status', {}, 'detail', {});
dFree = fullfile(p.dir.verification, 'free_free');
if ~exist(dFree, 'dir'), mkdir(dFree); end


%% 1. NASTRAN FREE-FREE REFERENCE
% Same deck as step 2, without the SPC request, with 6 more roots for the
% rigid-body modes (EIGRL V1 slightly negative so that they are found) and
% the mode shapes of P and C only.
Lb = readlines(fullfile(p.dir.fem, [job '.bdf']));
Lb(contains(Lb, 'SPC = 2')) = [];
Lb(contains(Lb, 'VECTOR(SORT1,REAL)=ALL')) = "   VECTOR(SORT1,REAL)=10";
iE = find(startsWith(Lb, 'ECHO'), 1);
nTiles = load(fullfile(p.dir.fem, [job '_model.mat']), 'N').N;          % grids 1..N = P and C
Lb = [Lb(1:iE); "SET 10 = 1 THRU " + nTiles; Lb(iE+1:end)];
iR = find(startsWith(Lb, 'EIGRL'), 1);
Lb(iR) = sprintf('EIGRL   %8d%8s%8s%8d%8d%8s%8s%8s', 1, '-.01', '', p.analysis.nModes + 6, 0, '', '', 'MASS');
bdfFree = fullfile(dFree, [job '_free.bdf']);
writelines(Lb, bdfFree);
nas = vla.run_nastran(bdfFree, p);
txt = fileread(nas.f06);
k   = strfind(txt, 'R E A L   E I G E N V A L U E S');
t   = regexp(txt(k(1):end), ['\n\s*(\d+)\s+(\d+)\s+([-+\d.E]+)\s+([-+\d.E]+)\s+([-+\d.E]+)' ...
                             '\s+([-+\d.E]+)\s+([-+\d.E]+)[ \t\r]*(?=\n)'], 'tokens');
A   = cellfun(@str2double, vertcat(t{:}));  [~, iu] = unique(A(:,1));  A = A(iu, :);
fFreeNas = A(:, 5);
nRigNas  = nnz(fFreeNas < 1e-3);
fprintf('==================== 1. NASTRAN FREE-FREE ====================\n');
fprintf('%d modes: %d rigid-body modes (max %.1e Hz), first elastic modes %s Hz (%.0f s)\n', numel(fFreeNas), ...
        nRigNas, max(fFreeNas(1:6)), mat2str(fFreeNas(7:10)', 5), nas.time);
res(end+1) = check('Nastran free-free: 6 rigid-body modes', nRigNas == 6, sprintf('%d modes below 1e-3 Hz', nRigNas));
fElNas = fFreeNas(7:end);


%% 2. SDTlib CLAMPED (your model <job>_sdt_pure, or a copy built here)
mdlC = [job '_sdt_pure'];
if ~bdIsLoaded(mdlC)
    if isfile(fullfile(p.dir.simulink, [mdlC '.slx'])), load_system(fullfile(p.dir.simulink, [mdlC '.slx']));
    else, build_model(mdlC, p, 'off'); end
end
tL  = tic;
sysC = linearize(mdlC);
plC = eig(sysC.A);
pc  = plC(imag(plC) > 0);  [wc, i] = sort(abs(pc));  zc = -real(pc(i))./wc;
errC = max(abs(wc/2/pi./Ck.freq(1:nf) - 1));
G0  = dcgain(sysC);
errMc = norm(-G0(:, 1:6) - MO, 'fro')/norm(MO, 'fro');
fprintf('\n==================== 2. SDTlib CLAMPED (free = off) ====================\n');
fprintf('%s: order %d, %d pole pairs, %d poles at zero (linearize %.0f s)\n', mdlC, order(sysC), numel(wc), ...
        nnz(abs(plC) < 1e-6), toc(tL));
fprintf('Frequencies vs Nastran clamped: max rel. error %.1e; damping %.4f\n', errC, mean(zc));
fprintf('-dcgain(a_P -> W_P) vs Nastran MO: %.1e (mass %.2f kg)\n', errMc, -G0(1, 1));
res(end+1) = check('Clamped: no rigid-body mode (P is driven)', nnz(abs(plC) < 1e-6) == 0, '');
res(end+1) = check('Clamped: poles = Nastran clamped frequencies', errC < 1e-5, sprintf('%.1e', errC));
res(end+1) = check('Clamped: static mass = Nastran MO', errMc < 1e-6, sprintf('%.1e', errMc));


%% 3. SDTlib FREE (free = on)
mdlF = [job '_sdt_free'];
if ~bdIsLoaded(mdlF)
    if isfile(fullfile(p.dir.simulink, [mdlF '.slx'])), load_system(fullfile(p.dir.simulink, [mdlF '.slx']));
    else, build_model(mdlF, p, 'on'); end
end
tL  = tic;
sysF = linearize(mdlF);
plF = eig(sysF.A);
nZero = nnz(abs(plF) < 1e-6);
pf  = plF(imag(plF) > 1e-9);  [wf, i] = sort(abs(pf));
fSdtFree = wf/2/pi;
n   = min(numel(fSdtFree), numel(fElNas));
errF = fSdtFree(1:n)./fElNas(1:n) - 1;
sLow = 1i*1e-4*2*pi*Ck.freq(1);
Gacc = sysF.C(1:6, :)*((sLow*eye(order(sysF)) - sysF.A)\sysF.B) + sysF.D(1:6, :);
Mest = inv(real(Gacc));
errMf = norm(Mest - MO, 'fro')/norm(MO, 'fro');
nGood = find(abs(errF) > 0.02, 1) - 1;  if isempty(nGood), nGood = n; end
fprintf('\n==================== 3. SDTlib FREE (free = on) ====================\n');
fprintf('%s: order %d = %d poles at zero (%d rigid-body modes) + %d pole pairs (linearize %.0f s)\n', ...
        mdlF, order(sysF), nZero, nZero/2, numel(wf), toc(tL));
fprintf('Free-free frequencies vs Nastran: max |err| modes 1-10 %.2f %%, 1-20 %.2f %%; within 2 %% up to mode %d (%.2f Hz)\n', ...
        100*max(abs(errF(1:10))), 100*max(abs(errF(1:min(20, n)))), nGood, fElNas(max(nGood, 1)));
fprintf('Rigid-body mass from the free model (low-frequency a_P/W_P inverted) vs MO: %.1e\n', errMf);
res(end+1) = check('Free: 6 rigid-body modes (12 poles at zero)', nZero == 12, sprintf('%d poles at zero', nZero));
res(end+1) = check('Free: rigid-body mass = Nastran MO', errMf < 1e-6, sprintf('%.1e', errMf));
res(end+1) = check('Free: first 10 free-free modes within 1 %', max(abs(errF(1:10))) < 0.01, ...
                   sprintf('max %.2f %%', 100*max(abs(errF(1:10)))));


%% 4. FIGURE
cG1 = vla.pal('g1'); cOr = vla.pal('or'); cRf = vla.pal('rf'); cGr = vla.pal('gr');
f = vla.new_fig(1500, 540);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('SDTlib reflector (%d clamped modes) vs Nastran: clamped and free-free', nf), 'FontWeight', 'bold');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
plot(ax, 1:nf, Ck.freq(1:nf), '-o', 'Color', cG1, 'LineWidth', 1.5, 'MarkerFaceColor', cG1, 'MarkerSize', 4);
plot(ax, 1:nf, wc/2/pi, 'x', 'Color', cG1, 'MarkerSize', 9, 'LineWidth', 1.2);
plot(ax, 1:numel(fElNas), fElNas, '-s', 'Color', cRf, 'LineWidth', 1.5, 'MarkerFaceColor', cRf, 'MarkerSize', 4);
plot(ax, 1:numel(fSdtFree), fSdtFree, 'x', 'Color', cOr, 'MarkerSize', 9, 'LineWidth', 1.2);
set(ax, 'YScale', 'log');  ylim(ax, [0.01, 10]);
xlabel(ax, 'mode number (elastic modes)');  ylabel(ax, 'frequency [Hz]');
legend(ax, {'Nastran clamped at P', 'SDTlib clamped (free = off)', 'Nastran free-free', ...
       'SDTlib free (free = on)'}, 'Location', 'southeast');
title(ax, sprintf('(a) Frequencies: + %d rigid-body modes at 0 Hz in the free models', nZero/2));
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
plot(ax, 1:nf, 100*abs(wc/2/pi./Ck.freq(1:nf) - 1), '-o', 'Color', cG1, 'LineWidth', 1.5, 'MarkerFaceColor', cG1, 'MarkerSize', 4);
plot(ax, 1:n, 100*abs(errF), '-s', 'Color', cOr, 'LineWidth', 1.5, 'MarkerFaceColor', cOr, 'MarkerSize', 4);
yline(ax, 2, ':', '2 %', 'Color', cGr);
set(ax, 'YScale', 'log');
xlabel(ax, 'mode number (elastic modes)');  ylabel(ax, '|SDTlib / Nastran - 1| [%]');
legend(ax, {'clamped (exact up to print precision)', sprintf('free-free (truncation to %d clamped modes)', nf)}, ...
       'Location', 'northwest');
title(ax, '(b) Relative difference');
vla.save_fig(f, p, '27_sdt_modes_check');


%% 5. SUMMARY
fprintf('\n==================== 5. SUMMARY ====================\n');
for i = 1:numel(res), fprintf('  [%-4s] %-46s %s\n', res(i).status, res(i).name, res(i).detail); end
fprintf('%d checks: %d FAIL.\n', numel(res), nnz(strcmp({res.status}, 'FAIL')));
save(fullfile(dFree, 'sdt_modes_check.mat'), 'fFreeNas', 'fSdtFree', 'errF', 'wc', 'Mest', 'res');


%% ========================================================================
function r = check(name, ok, detail)
if ok, st = 'PASS'; else, st = 'FAIL'; end
r = struct('name', name, 'status', st, 'detail', detail);
end


function build_model(mdl, p, freeFlag)
% Minimal model: SDTlib reflector, zero wrenches on the children, root port
% on P (motion in / wrench out if free = off; wrench in / motion out if on).
job = p.analysis.jobName;
N   = load(fullfile(p.dir.fem, [job '_model.mat']), 'N').N;  nC = N - 1;    % children = grids 2..N
new_system(mdl);  load_system('SDTlibV1');
blk = [mdl '/Reflector'];  h = 120 + 14*nC;
add_block('SDTlibV1/6 dof bodies/ N ports Nastran (free) body', blk, 'Position', [400 60 560 60 + h], ...
    'fbdf', ['''' job ''''], 'ff06', ['''' job '_sdt'''], 'P_gp', '1', 'C_gp', sprintf('(2:%d)''', N), ...
    'nf', num2str(p.sdt.nModes), 'Xi', num2str(p.sdt.damping), 'free', freeFlag, 'uw_var', '0', ...
    'Nflex_w', '0', 'uls_var', '0', 'Nflex_LP', '0', 'uev_var', '0', 'Nflex_EV', '0');
pr = get_param(blk, 'PortHandles');
add_block('simulink/Sources/Constant', [mdl '/zero W'], 'Value', 'zeros(6,1)', 'Position', [200 60 260 90]);
if strcmp(freeFlag, 'on'), nIn = 6; inName = 'W_P'; outName = 'm_P';
else, nIn = 18; inName = 'm_P'; outName = 'W_P'; end
add_block('simulink/Sources/In1', [mdl '/' inName], 'Position', [200 h + 20 230 h + 34], 'PortDimensions', num2str(nIn));
add_block('simulink/Sinks/Out1', [mdl '/' outName], 'Position', [700 h + 20 730 h + 34]);
pz = get_param([mdl '/zero W'], 'PortHandles');
for i = 1:nC
    add_line(mdl, pz.Outport(1), pr.Inport(i), 'autorouting', 'on');
    pos = get_param(pr.Outport(i), 'Position');
    tb = sprintf('%s/Term%d', mdl, i);
    add_block('simulink/Sinks/Terminator', tb, 'Position', [pos(1) + 30 pos(2) - 5 pos(1) + 40 pos(2) + 5]);
    tp = get_param(tb, 'PortHandles');  add_line(mdl, pr.Outport(i), tp.Inport(1));
end
pin = get_param([mdl '/' inName], 'PortHandles');  pout = get_param([mdl '/' outName], 'PortHandles');
add_line(mdl, pin.Outport(1), pr.Inport(nC + 1), 'autorouting', 'on');
add_line(mdl, pr.Outport(nC + 1), pout.Inport(1), 'autorouting', 'on');
save_system(mdl, fullfile(p.dir.simulink, [mdl '.slx']));
end
