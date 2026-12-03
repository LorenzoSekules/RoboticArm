%% ANTENNA_FEM_CHECK - sanity checks of the Nastran modal analysis of the reflector
%
% PURPOSE
%   Read fem/antenna_30m.f06 (SOL 103, reflector clamped at the parent node
%   P) and verify that the model is physically sound BEFORE it is used in
%   SDTlib:
%     1. the job ended without FATAL messages;
%     2. mass, centre of gravity and inertia printed by the Grid Point Weight
%        Generator agree with the budget computed by antenna_fem.m from the
%        geometry alone (two independent computations -> units and assembly);
%     3. there is no mechanism: no (nearly) zero frequency, which would mean
%        tiles not connected or a latch without stiffness;
%     4. the first natural frequencies are in a sensible range;
%     5. how much mass the extracted modes represent (modal effective mass);
%   and draw the first mode shapes.
%
% INPUT : fem/antenna_30m.f06 and fem/antenna_30m_model.mat (antenna_fem.m)
% OUTPUT: a PASS / WARN / FAIL list, figures 21 and 22, fem/antenna_30m_check.mat
%
% Units: SI. Frame: FEM frame (origin at P, axes of the paraboloid).

clear; close all; clc;


%% 1. INPUTS
jobName   = 'antenna_30m';
femDir    = fullfile(fileparts(mfilename('fullpath')), 'fem');
figDir    = fullfile(fileparts(mfilename('fullpath')), 'figures');

tolMass   = 0.5e-2;       % relative error accepted on the total mass
tolCG     = 0.02;         % absolute error accepted on the centre of gravity [m]
tolInertia = 2e-2;        % relative error accepted on the inertia tensor at the CG
fMechanism = 1e-3;        % below this frequency a mode is treated as a mechanism [Hz]
fExpected = [0.2, 1.5];   % range expected for the first modes of a 30 m reflector [Hz]
nPlot     = 8;            % mode shapes to draw
saveFigs  = true;


%% 2. READ THE FILES
% The f06 is read once as text. Everything before the first eigenvector block
% (mass properties, eigenvalue table, modal effective mass) is small and is
% parsed line by line; the eigenvector blocks are parsed in one pass.

M   = load(fullfile(femDir, [jobName '_model.mat']));
f06 = fullfile(femDir, [jobName '.f06']);
assert(isfile(f06), 'File not found: %s (run antenna_fem.m with the licence available).', f06);
txt = fileread(f06);
d   = dir(f06);
kEV = strfind(txt, 'R E A L   E I G E N V E C T O R   N O .');
if isempty(kEV), head = txt; else, head = txt(1:kEV(1)); end

res = struct('name', {}, 'status', {}, 'detail', {});      % list of checks
fprintf('==================== 2. FILES ====================\n');
fprintf('%s: %.1f MB, %d eigenvector blocks\n', d.name, d.bytes/1e6, numel(kEV));


%% 3. JOB STATUS: fatal messages, singularities
% FATAL            : the job did not complete.
% AUTOSPC table    : degrees of freedom without stiffness removed by Nastran;
%                    none is expected (PARAM,K6ROT gives the drilling stiffness).
% MESSAGE 4698     : very large factor diagonal ratio = (near) mechanism.

nFatal = numel(strfind(txt, 'FATAL MESSAGE'));
nSing  = numel(strfind(head, 'G R I D   P O I N T   S I N G U L A R I T Y   T A B L E'));
n4698  = numel(strfind(head, 'MESSAGE 4698'));
res(end+1) = check('No FATAL message', nFatal == 0, sprintf('%d FATAL messages', nFatal));
res(end+1) = check('No singular degree of freedom (AUTOSPC)', nSing == 0, ...
                   sprintf('%d singularity tables in the f06', nSing), 'WARN');
res(end+1) = check('No ill-conditioning message (4698)', n4698 == 0, sprintf('%d messages', n4698));


%% 4. MASS PROPERTIES: Nastran GPWG against the geometric budget
% GPWG prints the rigid-body mass matrix MO at the reference point (here P,
% because of PARAM,GRDPNT,P), the mass, the centre of gravity and the
% inertia matrix I(S) at the centre of gravity. The budget in the model map
% comes from the element areas times the areal mass plus the latch masses.
% Sign convention: MO is the true rigid-body mass matrix (products of
% inertia with the tensor sign, -sum(m x y)); in I(S) Nastran prints the
% products of inertia as +sum(m x y). I(S) is converted to the tensor form
% before the comparison, and the full 6x6 MO at P is compared as well: it is
% the matrix SDTlib uses to build the rigid part of the body.

g = parse_gpwg(head);
B = M.budget;
g.I_cg = g.I_cg.*(2*eye(3) - 1);                    % Nastran I(S) -> inertia tensor
c   = B.cg;  cx = [0 -c(3) c(2); c(3) 0 -c(1); -c(2) c(1) 0];
MOb = [B.mass*eye(3), -B.mass*cx; B.mass*cx, B.I_P];   % rigid-body mass matrix at P, budget
errM  = abs(g.mass - B.mass)/B.mass;
errCG = norm(g.cg - B.cg);
errI  = norm(g.I_cg - B.I_cg, 'fro')/norm(B.I_cg, 'fro');
errMO = norm(g.MO - MOb, 'fro')/norm(MOb, 'fro');

fprintf('\n==================== 4. MASS PROPERTIES ====================\n');
fprintf('Reference point of GPWG: grid %d (parent node P = grid %d)\n', g.refPoint, M.P_gp);
fprintf('                         Nastran          budget        difference\n');
fprintf('Mass [kg]            %12.2f    %12.2f    %9.3f %%\n', g.mass, B.mass, 100*errM);
fprintf('CG x from P [m]      %12.4f    %12.4f    %9.1f mm\n', g.cg(1), B.cg(1), 1e3*(g.cg(1) - B.cg(1)));
fprintf('CG y from P [m]      %12.4f    %12.4f    %9.1f mm\n', g.cg(2), B.cg(2), 1e3*(g.cg(2) - B.cg(2)));
fprintf('CG z from P [m]      %12.4f    %12.4f    %9.1f mm\n', g.cg(3), B.cg(3), 1e3*(g.cg(3) - B.cg(3)));
lab = {'Ixx', 'Iyy', 'Izz', 'Ixy', 'Ixz', 'Iyz'}; ij = [1 1; 2 2; 3 3; 1 2; 1 3; 2 3];
for q = 1:6
    fprintf('%s at CG [kg m^2]  %12.4e    %12.4e\n', lab{q}, g.I_cg(ij(q,1), ij(q,2)), B.I_cg(ij(q,1), ij(q,2)));
end
fprintf('Inertia tensor at the CG: relative difference %.4f %%\n', 100*errI);
fprintf('Rigid-body mass matrix MO at P (6x6): relative difference %.4f %%\n', 100*errMO);
fprintf('Areal mass check: %.1f kg over %.1f m^2 = %.3f kg/m^2 (tiles %.2f + latches)\n', ...
        g.mass, B.area, g.mass/B.area, B.arealMass);

res(end+1) = check('GPWG reference point is P', g.refPoint == M.P_gp, sprintf('reference grid %d', g.refPoint));
res(end+1) = check('Total mass', errM <= tolMass, sprintf('%.1f kg, %.3f %% from the budget', g.mass, 100*errM));
res(end+1) = check('Centre of gravity', errCG <= tolCG, sprintf('%.1f mm from the budget', 1e3*errCG));
res(end+1) = check('Inertia tensor at the CG', errI <= tolInertia, sprintf('%.3f %% from the budget', 100*errI));
res(end+1) = check('Rigid-body mass matrix MO at P', errMO <= tolInertia, sprintf('%.3f %% from the budget', 100*errMO));
res(end+1) = check('Symmetry about the plane x = 0', abs(g.cg(1)) < 1e-3 && ...
                   max(abs([g.I_cg(1,2), g.I_cg(1,3)]))/g.I_cg(1,1) < 1e-4, ...
                   sprintf('CG x = %.2e m', g.cg(1)), 'WARN');


%% 5. NATURAL FREQUENCIES AND MECHANISMS
% With the reflector clamped at P every mode must have a positive stiffness.
% A frequency close to zero means a rigid-body motion left free: tiles not
% attached, or a latch direction without stiffness.

E = parse_eigenvalues(head);
nRoots = numel(E.freq);
nMech  = nnz(E.freq < fMechanism | E.eig <= 0);
fprintf('\n==================== 5. FREQUENCIES ====================\n');
fprintf('Modes found: %d (requested %d)\n', nRoots, M.nModes);
fprintf('  mode   f [Hz]      period [s]\n');
for i = 1:min(nRoots, 12)
    fprintf('  %4d   %9.5f   %9.2f\n', i, E.freq(i), 1/E.freq(i));
end
if nRoots > 12, fprintf('  ...    (highest extracted mode: %.4f Hz)\n', E.freq(end)); end

res(end+1) = check('All requested modes found', nRoots == M.nModes, sprintf('%d of %d', nRoots, M.nModes));
res(end+1) = check('No mechanism (zero-frequency mode)', nMech == 0, ...
                   sprintf('%d modes below %.0e Hz, f1 = %.4g Hz', nMech, fMechanism, E.freq(1)));
inBand = E.freq(1) >= fExpected(1) && E.freq(1) <= fExpected(2);
res(end+1) = check(sprintf('First frequency in %.1f-%.1f Hz', fExpected), inBand, ...
                   sprintf('f1 = %.4f Hz', E.freq(1)), 'WARN');

% Order of magnitude expected when the latches govern the bending: with ONE
% latch per edge the moment across an edge is carried only by the latch
% rotational stiffness K_fold, so the reflector behaves like a plate of
% bending stiffness D_eq ~ K_fold in series with the sandwich stiffness D.
S = M.sandwich;
Dpanel = S.E_skin*S.t_skin*(S.t_core + S.t_skin)^2/2/(1 - S.nu_skin^2);
Kfold  = M.latch.K(5);
Deq    = 1/(1/Dpanel + 1/Kfold);
Lref   = sqrt(4*B.area/pi);                         % diameter of the equivalent disc
fPlate = 3.52/(2*pi)*sqrt(Deq/(g.mass/B.area*Lref^4));   % cantilever strip of length Lref
fprintf(['Hand estimate (cantilever plate, D_panel = %.3g N.m in series with K_fold = %.3g N.m/rad,\n' ...
         '               length %.1f m): f1 ~ %.3f Hz\n'], Dpanel, Kfold, Lref, fPlate);


%% 6. MODAL EFFECTIVE MASS
% Fraction of the rigid-body mass (translations) and inertia about P
% (rotations) carried by each mode: it tells whether the extracted modes are
% enough to represent the reaction of the reflector on the boom. What is
% missing is kept by SDTlib as residual mass (matrix DPa0).

F = parse_meffmass(head);
fprintf('\n==================== 6. MODAL EFFECTIVE MASS ====================\n');
fprintf('Cumulative fraction with %d modes:  T1 %.3f  T2 %.3f  T3 %.3f | R1 %.3f  R2 %.3f  R3 %.3f\n', ...
        nRoots, F.sumT(end, :), F.sumR(end, :));
[~, iT] = max(F.fracT, [], 1); [~, iR] = max(F.fracR, [], 1);
fprintf('Most important mode for each direction: T1 mode %d, T2 mode %d, T3 mode %d, R1 %d, R2 %d, R3 %d\n', iT, iR);
res(end+1) = check('Modes carry most of the inertia about P (>= 80 %)', all(F.sumR(end, :) >= 0.8), ...
                   sprintf('rotations %.2f / %.2f / %.2f', F.sumR(end, :)), 'WARN');


%% 7. MODE SHAPES
% Eigenvectors of all grids (VECTOR=ALL). For each mode the displacement
% normal to the reflector is shown: it is the component that changes the RF
% path length. Shapes are mass-normalised, so only the pattern matters.

V = parse_eigenvectors(txt, kEV);
nShapes = size(V.T, 3);
[tf, loc] = ismember(M.grid.id, V.id);
assert(all(tf), 'Some grids of the model map are missing in the f06 eigenvectors.');
Xpar = M.grid.xyz + M.origin_in_paraboloid;                     % paraboloid frame
nrm  = [-Xpar(:,1)/(2*M.F), -Xpar(:,2)/(2*M.F), ones(size(Xpar,1), 1)];
nrm  = nrm./vecnorm(nrm, 2, 2);
wN   = zeros(numel(M.grid.id), nShapes);                        % normal displacement
for m = 1:nShapes
    wN(:, m) = sum(V.T(loc, :, m).*nrm, 2);
end
[~, qLoc] = ismember(M.quad, M.grid.id);                        % quads as row indices
iC = ismember(M.grid.id, [M.P_gp; M.C_gp]);                     % tile centres
rmsTile = sqrt(mean(wN(iC, :).^2, 1));
fprintf('\n==================== 7. MODE SHAPES ====================\n');
fprintf('%d shapes read for %d grids. Clamped node displacement: %.1e (must be 0)\n', ...
        nShapes, numel(V.id), max(abs(V.T(V.id == M.P_gp, :, :)), [], 'all'));
res(end+1) = check('Parent node fixed in every mode', max(abs(V.T(V.id == M.P_gp, :, :)), [], 'all') < 1e-12, '');


%% 8. FIGURES
if saveFigs && ~exist(figDir, 'dir'), mkdir(figDir); end
cG1 = [44 95 45]/255; cOr = [180 83 9]/255; cRf = [37 99 160]/255; cGr = [107 114 128]/255; cTx = [26 26 26]/255;

% ---- Figure 21: first mode shapes (front view, colour = normal displacement)
f1 = figure('Color', 'w', 'Units', 'pixels', 'Position', [40 40 1800 950]);
nP = min(nPlot, nShapes);
tl = tiledlayout(f1, 2, ceil(nP/2), 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf(['Mode shapes of the reflector clamped at P (star): displacement normal to the surface, ' ...
      'each mode scaled to its maximum']), 'FontWeight', 'bold');
for m = 1:nP
    ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); axis(ax, 'off');
    w = wN(:, m)/max(abs(wN(:, m)));
    patch(ax, 'Faces', qLoc, 'Vertices', M.grid.xyz(:, 1:2), 'FaceVertexCData', w, ...
          'FaceColor', 'interp', 'EdgeColor', 'none');
    plot(ax, 0, 0, 'p', 'MarkerSize', 12, 'MarkerFaceColor', [185 28 28]/255, 'MarkerEdgeColor', 'k');
    colormap(ax, div_map(256)); clim(ax, [-1 1]);
    title(ax, {sprintf('mode %d:  %.4f Hz', m, E.freq(m)), ...
               sprintf('eff. inertia R1/R2/R3: %.0f / %.0f / %.0f %%', 100*F.fracR(m, :))}, 'FontSize', 10);
end
cb = colorbar(ax, 'eastoutside'); cb.Label.String = 'normal displacement / max';
if saveFigs, exportgraphics(f1, fullfile(figDir, '21_fem_modes.png'), 'Resolution', 200); end

% ---- Figure 22: frequencies and cumulative effective mass
f2 = figure('Color', 'w', 'Units', 'pixels', 'Position', [60 60 1700 520]);
tl = tiledlayout(f2, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
patch(ax, [0 nRoots+1 nRoots+1 0], fExpected([1 1 2 2]), cG1, 'FaceAlpha', 0.10, 'EdgeColor', 'none');
plot(ax, 1:nRoots, E.freq, '-o', 'Color', cG1, 'LineWidth', 1.5, 'MarkerFaceColor', cG1, 'MarkerSize', 4);
set(ax, 'YScale', 'log', 'XLim', [0 nRoots+1]);
xlabel(ax, 'mode number'); ylabel(ax, 'frequency [Hz]');
legend(ax, {sprintf('expected range of the first modes (%.1f-%.1f Hz)', fExpected), 'Nastran, clamped at P'}, ...
       'Location', 'southeast');
title(ax, sprintf('(a) Natural frequencies: f_1 = %.4f Hz', E.freq(1)));
sty = {'-', '--', ':'}; col = {cG1, cOr, cRf};
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
for q = 1:3, plot(ax, 1:nRoots, 100*F.sumT(:, q), sty{q}, 'Color', col{q}, 'LineWidth', 2); end
set(ax, 'XLim', [0 nRoots+1], 'YLim', [0 100]);
xlabel(ax, 'number of modes kept'); ylabel(ax, 'cumulative effective mass [%]');
legend(ax, {'T1 (x)', 'T2 (y)', 'T3 (z, boresight)'}, 'Location', 'southeast');
title(ax, '(b) Translations: share of the mass');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
for q = 1:3, plot(ax, 1:nRoots, 100*F.sumR(:, q), sty{q}, 'Color', col{q}, 'LineWidth', 2); end
set(ax, 'XLim', [0 nRoots+1], 'YLim', [0 100]);
xlabel(ax, 'number of modes kept'); ylabel(ax, 'cumulative effective inertia about P [%]');
legend(ax, {'R1 (about x)', 'R2 (about y)', 'R3 (about z)'}, 'Location', 'southeast');
title(ax, '(c) Rotations about P: share of the inertia');
if saveFigs, exportgraphics(f2, fullfile(figDir, '22_fem_modal_mass.png'), 'Resolution', 200); end


%% 9. SUMMARY
fprintf('\n==================== 9. SUMMARY ====================\n');
for i = 1:numel(res)
    fprintf('  [%-4s] %-48s %s\n', res(i).status, res(i).name, res(i).detail);
end
nFail = nnz(strcmp({res.status}, 'FAIL')); nWarn = nnz(strcmp({res.status}, 'WARN'));
fprintf('%d checks: %d FAIL, %d WARN.\n', numel(res), nFail, nWarn);
if nFail == 0
    fprintf('The model can be imported in SDTlib: P = grid %d, C = grids %d ... %d (antenna_sdt_test.m).\n', ...
            M.P_gp, M.C_gp(1), M.C_gp(end));
end
out = struct('gpwg', g, 'freq', E.freq, 'meff', F, 'checks', res, 'rmsNormalTileCentres', rmsTile);
save(fullfile(femDir, [jobName '_check.mat']), '-struct', 'out');


%% ========================================================================
%  LOCAL FUNCTIONS
%  ========================================================================

function r = check(name, ok, detail, levelIfBad)
% One line of the check list. levelIfBad = 'FAIL' (default) or 'WARN'.
if nargin < 4, levelIfBad = 'FAIL'; end
if ok, st = 'PASS'; else, st = levelIfBad; end
r = struct('name', name, 'status', st, 'detail', detail);
end


function g = parse_gpwg(txt)
% Grid Point Weight Generator output: reference grid, 6x6 rigid mass matrix
% MO at the reference point, mass, centre of gravity (from the reference
% point, basic axes) and inertia tensor I(S) at the centre of gravity.
k = strfind(txt, 'G R I D   P O I N T   W E I G H T   G E N E R A T O R');
assert(~isempty(k), 'GPWG output not found in the f06 (PARAM,GRDPNT missing?).');
blk = txt(k(1):min(end, k(1) + 6000));
g.refPoint = str2double(regexp(blk, 'REFERENCE POINT =\s*(\d+)', 'tokens', 'once'));
rows = regexp(blk, '\*([^\*\n]+)\*', 'tokens');                 % text between two asterisks
num  = cellfun(@(c) sscanf(c{1}, '%f')', rows, 'UniformOutput', false);
n6   = find(cellfun(@numel, num) == 6, 6);
g.MO = vertcat(num{n6});
kS   = strfind(blk, 'I(S)'); kQ = strfind(blk, 'I(Q)');
rowsI = regexp(blk(kS(1):kQ(1)), '\*([^\*\n]+)\*', 'tokens');
g.I_cg = cell2mat(cellfun(@(c) sscanf(c{1}, '%f')', rowsI', 'UniformOutput', false));
ml = regexp(blk, '\n\s+[XYZ]\s+([-+\d.E]+)\s+([-+\d.E]+)\s+([-+\d.E]+)\s+([-+\d.E]+)', 'tokens');
ml = cellfun(@str2double, vertcat(ml{:}));                      % rows X, Y, Z: mass, xcg, ycg, zcg
g.mass = ml(1, 1);
g.cg   = [ml(2, 2), ml(1, 3), ml(1, 4)];                        % x from the Y row, y and z from the X row
end


function E = parse_eigenvalues(txt)
% Table "R E A L   E I G E N V A L U E S": mode, order, eigenvalue, rad/s,
% Hz, generalized mass and stiffness.
k = strfind(txt, 'R E A L   E I G E N V A L U E S');
assert(~isempty(k), 'Eigenvalue table not found in the f06.');
pat = '\n\s*(\d+)\s+(\d+)\s+([-+\d.E]+)\s+([-+\d.E]+)\s+([-+\d.E]+)\s+([-+\d.E]+)\s+([-+\d.E]+)[ \t\r]*(?=\n)';
t = regexp(txt(k(1):end), pat, 'tokens');
A = cellfun(@str2double, vertcat(t{:}));
[~, iu] = unique(A(:, 1));  A = A(iu, :);
E.mode = A(:, 1); E.eig = A(:, 3); E.omega = A(:, 4); E.freq = A(:, 5); E.genMass = A(:, 6); E.genStiff = A(:, 7);
end


function F = parse_meffmass(txt)
% Tables "MODAL EFFECTIVE MASS FRACTION" for translations and rotations
% (fraction and running sum for each of the three directions).
F.fracT = []; F.sumT = []; F.fracR = []; F.sumR = [];
lines = regexp(txt, '\r?\n', 'split');
state = '';
for i = 1:numel(lines)
    L = lines{i};
    if contains(L, 'MODAL EFFECTIVE MASS FRACTION')
        state = 'frac?';
    elseif strcmp(state, 'frac?') && contains(L, 'TRANSLATIONAL')
        state = 'T';
    elseif strcmp(state, 'frac?') && contains(L, 'ROTATIONAL')
        state = 'R';
    elseif contains(L, 'MODAL PARTICIPATION FACTORS') || contains(L, 'MODAL EFFECTIVE MASS  ') ...
            || contains(L, 'MODAL EFFECTIVE WEIGHT') || contains(L, 'E I G E N V E C T O R')
        state = '';
    elseif any(strcmp(state, {'T', 'R'}))
        v = sscanf(L, '%f')';
        if numel(v) == 8 && v(1) == round(v(1)) && ~any(isletter(strrep(strrep(L, 'E', ''), 'D', '')))
            if state == 'T'
                F.fracT(v(1), :) = v([3 5 7]); F.sumT(v(1), :) = v([4 6 8]);
            else
                F.fracR(v(1), :) = v([3 5 7]); F.sumR(v(1), :) = v([4 6 8]);
            end
        end
    end
end
assert(~isempty(F.fracT) && ~isempty(F.fracR), 'Modal effective mass tables not found (MEFFMASS missing?).');
end


function V = parse_eigenvectors(txt, kEV)
% All eigenvector blocks: V.id (grid numbers) and V.T(grid, 1:3, mode),
% V.R(grid, 1:3, mode). Data lines look like "   1001   G   t1 t2 t3 r1 r2 r3".
assert(~isempty(kEV), 'No eigenvector output in the f06 (VECTOR=ALL missing?).');
lines = splitlines(string(txt(kEV(1):end)));
lines = lines(contains(lines, "  G  "));
A = sscanf(char(strjoin(lines, newline)), '%d G %f %f %f %f %f %f', [7, Inf])';
% the block header is repeated on every page: count the distinct mode numbers
hdr = regexp(txt(kEV(1):end), 'E I G E N V E C T O R   N O \.\s+(\d+)', 'tokens');
nModes = numel(unique(cellfun(@(c) str2double(c{1}), hdr)));
nGrid = size(A, 1)/nModes;
assert(abs(nGrid - round(nGrid)) < 1e-9, 'Eigenvector output: %d lines for %d modes.', size(A, 1), nModes);
V.id = A(1:nGrid, 1);
assert(isequal(repmat(V.id, nModes, 1), A(:, 1)), 'Eigenvector blocks do not list the same grids.');
V.T = permute(reshape(A(:, 2:4)', 3, nGrid, nModes), [2 1 3]);
V.R = permute(reshape(A(:, 5:7)', 3, nGrid, nModes), [2 1 3]);
end


function cmap = div_map(n)
% Diverging map: blue - light grey - orange (two hues, neutral midpoint).
c = [37 99 160; 236 238 240; 180 83 9]/255;
cmap = interp1([0 0.5 1], c, linspace(0, 1, n));
end
