%% ANTENNA_FEM_VERIFICATION - modelling checks of the reflector FEM (optional)
%
% PURPOSE
%   Three studies that justify choices of antenna_2_fem.m. Run by hand when
%   the model or its parameters change; they do not touch the main files.
%
%   STUDY 1 - where the nodes and the latches sit through the thickness
%     A (adopted)  nodes on the reflecting face, laminate behind (Z0 = -t),
%                  latch nodes at mid-thickness (RBE2 arms of t/2)
%     B (classic)  nodes on the mid-surface, latch nodes at mid-thickness
%     C (wrong)    nodes on the reflecting face, latch nodes ON THE FACE
%     A and B are the same physical structure: their modes must agree (the
%     offset laminate + RBE2 arm put the latch loads in the mid-plane, no
%     spurious moment). C shows the effect of an eccentric latch.
%
%   STUDY 2 - mesh convergence of the global modes (p.studies.nSubList)
%     nSub = 6, 12, 18 keep the latch bracket and the boom fitting at
%     EXACTLY the same physical size, so only the discretisation changes.
%
%   STUDY 3 - width of the latch bracket (p.studies.bracketList)
%     The RBE2 bracket makes a length of tile edge rigid with the latch: it
%     is a modelling parameter of the joint, to be set from the real latch
%     design. Its influence is compared with the mesh error.
%
%   Modes are paired by MAC of the tile-centre motions (grids 1..N exist in
%   every model at the same position), so close modes that swap order are
%   compared correctly.
%
% Runs Nastran (licence / VPN needed) in fem/verification/, with the mode
% shapes printed only for P and C (small f06). About 5 minutes in total.
% OUTPUT: figures 25 (study 1) and 26 (studies 2-3), fem/verification/verification.mat

clear;
addpath(fileparts(mfilename('fullpath')));
p   = antenna_params();
geo = load(p.file.geometry);
assert(isequal(geo.params, vla.geometry_inputs(p)), 'Geometry out of date: run antenna_1_geometry.m first.');
if ~exist(p.dir.verification, 'dir'), mkdir(p.dir.verification); end
nCmp = p.studies.nModesCompared;
keepIds = (1:geo.L.N)';                       % P and C: tile centres


%% 1. STUDY 1 - NODE SURFACE AND LATCH LEVEL
variants = struct('name', {'A_face_latchMid', 'B_mid_latchMid', 'C_face_latchFace'}, ...
                  'nodeSurface', {'face', 'mid', 'face'}, 'latchLevel', {'mid', 'mid', 'face'}, ...
                  'label', {'A: nodes on the face, latch at mid-thickness (adopted)', ...
                            'B: nodes on the mid-surface, latch at mid-thickness', ...
                            'C: nodes on the face, latch on the face (eccentric)'});
fprintf('==================== STUDY 1: NODE SURFACE AND LATCH LEVEL (nSub = %d) ====================\n', p.mesh.nSub);
S1 = cell(1, 3);
for v = 1:3
    q = p;  q.fem.nodeSurface = variants(v).nodeSurface;  q.fem.latchLevel = variants(v).latchLevel;
    S1{v} = run_case(geo, q, fullfile(p.dir.verification, variants(v).name), keepIds);
    fprintf('%-56s f1..4 = %s Hz\n', variants(v).label, mat2str(S1{v}.freq(1:4)', 5));
end
[dB, macB] = compare_modes(S1{1}, S1{2}, nCmp);
[dC, macC] = compare_modes(S1{1}, S1{3}, nCmp);
fprintf('B vs A: max |df/f| = %.3f %%, min MAC = %.4f   (same structure: must agree)\n', max(abs(dB)), min(macB));
fprintf('C vs A: max |df/f| = %.3f %%, min MAC = %.4f   (eccentric latch)\n', max(abs(dC)), min(macC));


%% 2. STUDY 2 - MESH CONVERGENCE
nList = p.studies.nSubList(:)';
fprintf('\n==================== STUDY 2: MESH CONVERGENCE ====================\n');
fprintf(' nSub  element[m]    grids   bracket[m]  fitting r[m]  nodes in fitting  time[s]   f1 [Hz]\n');
S2 = cell(1, numel(nList));
for i = 1:numel(nList)
    q = p;  q.mesh.nSub = nList(i);
    S2{i} = run_case(geo, q, fullfile(p.dir.verification, sprintf('nSub%02d', nList(i))), keepIds);
    m = S2{i}.mesh;
    fprintf('%5d %10.3f %9d %11.3f %13.3f %14d %10.0f %10.5f\n', nList(i), m.hEl, m.nGrid, ...
            m.bracketHalfWidth, m.fittingRadius, S2{i}.nFit, S2{i}.time, S2{i}.freq(1));
end
errF = zeros(numel(nList), nCmp);  macF = errF;
for i = 1:numel(nList)
    [errF(i, :), macF(i, :)] = compare_modes(S2{end}, S2{i}, nCmp);
end
iAdopt = find(nList == p.mesh.nSub, 1);
fprintf('Difference from the finest mesh (nSub = %d), modes 1-%d paired by MAC:\n', nList(end), nCmp);
for i = 1:numel(nList) - 1
    fprintf('  nSub %2d: max |df/f| = %6.3f %% (modes 1-10: %6.3f %%), min MAC = %.4f%s\n', nList(i), ...
            max(abs(errF(i, :))), max(abs(errF(i, 1:10))), min(macF(i, :)), ifelse(i == iAdopt, '   <- adopted', ''));
end


%% 3. STUDY 3 - WIDTH OF THE LATCH BRACKET
bList = p.studies.bracketList(:)';
fprintf('\n==================== STUDY 3: LATCH BRACKET (nSub = %d) ====================\n', p.studies.nSubBracket);
S3 = cell(1, numel(bList));
for i = 1:numel(bList)
    q = p;  q.mesh.nSub = p.studies.nSubBracket;  q.latch.bracketHalfWidth = bList(i);
    S3{i} = run_case(geo, q, fullfile(p.dir.verification, sprintf('bracket%03.0f', 100*bList(i))), keepIds);
    fprintf('bracket half-width %.3f m (requested %.2f): f1..4 = %s Hz\n', S3{i}.mesh.bracketHalfWidth, ...
            bList(i), mat2str(S3{i}.freq(1:4)', 5));
end
iRef = find(abs(bList - p.latch.bracketHalfWidth) < 1e-9, 1);
errB = zeros(numel(bList), nCmp);
for i = 1:numel(bList), errB(i, :) = compare_modes(S3{iRef}, S3{i}, nCmp); end
fprintf('Change from the adopted bracket (%.2f m): %s %% on f1, max over modes 1-%d: %s %%\n', ...
        p.latch.bracketHalfWidth, mat2str(errB(:, 1)', 3), nCmp, mat2str(max(abs(errB), [], 2)', 3));
save(fullfile(p.dir.verification, 'verification.mat'), 'S1', 'S2', 'S3', 'variants', 'nList', 'bList', ...
     'errF', 'macF', 'errB', 'dB', 'dC', 'macB', 'macC');


%% 4. FIGURES
cG1 = vla.pal('g1'); cOr = vla.pal('or'); cRf = vla.pal('rf'); cGr = vla.pal('gr');
f = vla.new_fig(1500, 520);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('Study 1: nodes on the reflecting face, latch at mid-thickness (A) vs alternatives, nSub = %d', ...
      p.mesh.nSub), 'FontWeight', 'bold');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
plot(ax, 1:nCmp, dB, '-o', 'Color', cG1, 'LineWidth', 1.5, 'MarkerFaceColor', cG1, 'MarkerSize', 5);
plot(ax, 1:nCmp, dC, '-s', 'Color', cOr, 'LineWidth', 1.5, 'MarkerFaceColor', cOr, 'MarkerSize', 5);
yline(ax, 0, '-', 'Color', cGr);
xlabel(ax, 'mode number');  ylabel(ax, 'frequency difference from A [%]');
legend(ax, {variants(2).label, variants(3).label}, 'Location', 'best');
title(ax, '(a) Natural frequencies');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
plot(ax, 1:nCmp, macB, '-o', 'Color', cG1, 'LineWidth', 1.5, 'MarkerFaceColor', cG1, 'MarkerSize', 5);
plot(ax, 1:nCmp, macC, '-s', 'Color', cOr, 'LineWidth', 1.5, 'MarkerFaceColor', cOr, 'MarkerSize', 5);
ylim(ax, [min([macB(:); macC(:); 0.99]) - 0.002, 1.0005]);
xlabel(ax, 'mode number');  ylabel(ax, 'MAC with the paired mode of A');
legend(ax, {'B', 'C'}, 'Location', 'southwest');
title(ax, '(b) Mode shapes (motion of the tile centres)');
vla.save_fig(f, p, '25_fem_latch_modelling');

f = vla.new_fig(1500, 520);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'Studies 2-3: mesh convergence of the global modes and influence of the latch bracket', 'FontWeight', 'bold');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
cols = {cG1, vla.pal('g2'), cRf};
leg = {};
for i = 1:numel(nList) - 1
    plot(ax, 1:nCmp, abs(errF(i, :)), '-o', 'Color', cols{i}, 'LineWidth', 1.2 + 1.3*(i == iAdopt), ...
         'MarkerFaceColor', cols{i}, 'MarkerSize', 4);
    leg{end+1} = sprintf('nSub = %d (%.3f m)%s', nList(i), S2{i}.mesh.hEl, ifelse(i == iAdopt, ', adopted', '')); %#ok<SAGROW>
end
set(ax, 'YScale', 'log');
xlabel(ax, 'mode number');  ylabel(ax, sprintf('|frequency difference| from nSub = %d [%%]', nList(end)));
legend(ax, leg, 'Location', 'southeast');
title(ax, sprintf('(a) Mesh: same bracket (%.2f m) and fitting, finer elements', S2{1}.mesh.bracketHalfWidth));
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
cols = {cOr, cGr, cRf};  leg = {};
for i = 1:numel(bList)
    if i == iRef, continue; end
    plot(ax, 1:nCmp, errB(i, :), '-s', 'Color', cols{i}, 'LineWidth', 1.5, 'MarkerFaceColor', cols{i}, 'MarkerSize', 4);
    leg{end+1} = sprintf('bracket \\pm%.2f m', S3{i}.mesh.bracketHalfWidth);      %#ok<SAGROW>
end
yline(ax, 0, '-', 'Color', cGr);
xlabel(ax, 'mode number');  ylabel(ax, sprintf('frequency difference from bracket \\pm%.2f m [%%]', p.latch.bracketHalfWidth));
legend(ax, leg, 'Location', 'best');
title(ax, sprintf('(b) Latch bracket width (nSub = %d): a design input, not a mesh issue', p.studies.nSubBracket));
vla.save_fig(f, p, '26_fem_mesh_convergence');


%% ========================================================================
%  LOCAL FUNCTIONS
%  ========================================================================

function r = run_case(geo, q, folder, keepIds)
% Build, write (mode shapes of keepIds only) and run one variant.
if ~exist(folder, 'dir'), mkdir(folder); end
fem = vla.build_fem(geo, q);
bdf = fullfile(folder, [q.analysis.jobName '.bdf']);
vla.write_bdf(fem, q, bdf, keepIds);
t0  = tic;
nas = vla.run_nastran(bdf, q);
R   = vla.read_f06(nas.f06, true);
[~, loc] = ismember(keepIds, R.vec.id);
r.freq = R.freq;  r.gpwg = R.gpwg;  r.time = toc(t0);  r.mesh = fem.mesh;  r.nFit = numel(fem.hubDep);
r.T = R.vec.T(loc, :, :);                     % translations of the tile centres [N x 3 x modes]
end


function [dF, mac] = compare_modes(ref, cmp, n)
% Pair the first n modes of ref with the modes of cmp by the largest MAC
% (tile-centre translations) and return the relative frequency difference
% [%] and the MAC of each pair.
nB = size(cmp.T, 3);
dF = zeros(1, n);  mac = zeros(1, n);
for i = 1:n
    a = reshape(ref.T(:, :, i), [], 1);
    best = 0;  jb = i;
    for j = 1:nB
        b = reshape(cmp.T(:, :, j), [], 1);
        mj = (a'*b)^2/((a'*a)*(b'*b));
        if mj > best, best = mj; jb = j; end
    end
    mac(i) = best;  dF(i) = 100*(cmp.freq(jb)/ref.freq(i) - 1);
end
end


function out = ifelse(c, a, b)
if c, out = a; else, out = b; end
end
