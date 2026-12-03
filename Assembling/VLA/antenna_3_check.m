%% ANTENNA_3_CHECK - step 3: sanity checks of the Nastran modal analysis
%
% PURPOSE
%   Read fem/<job>.f06 (SOL 103, reflector clamped at the parent node P) and
%   verify that the model is physically sound BEFORE it is used in SDTlib:
%     1. the job ended without FATAL messages or singularities;
%     2. mass, centre of gravity, inertia and rigid-body mass matrix printed
%        by the Grid Point Weight Generator agree with the budget computed
%        by vla.build_fem from the geometry alone (two independent
%        computations -> units and assembly are right);
%     3. no mechanism: no (nearly) zero frequency (tiles not connected or a
%        latch direction without stiffness);
%     4. first natural frequencies against a hand estimate;
%     5. share of the mass carried by the extracted modes;
%   and draw the first mode shapes.
%
% INPUT : fem/<job>.f06, fem/<job>_model.mat      OUTPUT: PASS/WARN/FAIL list,
%         figures 21-22, fem/<job>_check.mat
% Frame: FEM frame (origin at P, axes of the paraboloid). Units: SI.

clear;               % figures of earlier runs stay open for comparison (close them by hand)
addpath(fileparts(mfilename('fullpath')));


%% 1. INPUTS AND TOLERANCES
p   = antenna_params();
job = p.analysis.jobName;
tolMass    = 0.5e-2;      % relative error accepted on the total mass
tolCG      = 0.02;        % error accepted on the centre of gravity [m]
tolInertia = 2e-2;        % relative error accepted on the inertia (tensor at CG, MO at P)
fMechanism = 1e-3;        % below this frequency a mode is a mechanism [Hz]
fExpected  = [0.2, 1.5];  % range quoted for the first modes of a 30 m reflector [Hz]
nPlot      = 8;           % mode shapes drawn


%% 2. READ THE FILES
M   = load(fullfile(p.dir.fem, [job '_model.mat']));
f06 = fullfile(p.dir.fem, [job '.f06']);
assert(isfile(f06), 'File not found: %s (run antenna_2_fem.m with the licence available).', f06);
R   = vla.read_f06(f06, true);
res = struct('name', {}, 'status', {}, 'detail', {});
d   = dir(f06);
fprintf('==================== 2. FILES ====================\n');
fprintf('%s: %.1f MB, %d modes, mode shapes of %d grids\n', d.name, d.bytes/1e6, numel(R.freq), numel(R.vec.id));


%% 3. JOB STATUS
res(end+1) = check('No FATAL message', R.status.nFatal == 0, sprintf('%d FATAL messages', R.status.nFatal));
res(end+1) = check('No singular degree of freedom (AUTOSPC)', R.status.nSingular == 0, ...
                   sprintf('%d singularity tables', R.status.nSingular), 'WARN');
res(end+1) = check('No ill-conditioning message (4698)', R.status.n4698 == 0, sprintf('%d messages', R.status.n4698));


%% 4. MASS PROPERTIES: Nastran GPWG against the geometric budget
% GPWG (PARAM,GRDPNT,P) prints the 6x6 rigid-body mass matrix MO at P, the
% mass, the CG and the inertia at the CG. The budget places the mass of each
% element at mid-thickness of the sandwich (behind the nodes when the nodes
% are on the reflecting face) and the latch masses at the latch nodes.
% NOTE: Nastran lumps the shell mass on the grid points (here the reflecting
% face) also when the laminate is offset (PCOMP Z0; verified identical with
% CQUAD4 ZOFFS): the stiffness sees the offset, the mass does not. The CG is
% then ~10 mm in front of its true position along the normal and the
% inertia differs by ~0.03 %: negligible for the dynamics, hence the 20 mm
% tolerance. The line "mass lumped on the nodes" shows the exact match.
g = R.gpwg;  B = M.budget;
c   = B.cg;  cx = [0 -c(3) c(2); c(3) 0 -c(1); -c(2) c(1) 0];
MOb = [B.mass*eye(3), -B.mass*cx; B.mass*cx, B.I_P];
errM  = abs(g.mass - B.mass)/B.mass;
errCG = norm(g.cg - B.cg);
errI  = norm(g.I_cg - B.I_cg, 'fro')/norm(B.I_cg, 'fro');
errMO = norm(g.MO - MOb, 'fro')/norm(MOb, 'fro');
errCGn = norm(g.cg - M.budgetNodes.cg);
fprintf('\n==================== 4. MASS PROPERTIES ====================\n');
fprintf('Reference point of GPWG: grid %d (parent node P = grid %d)\n', g.refPoint, M.P_gp);
fprintf('                         Nastran          budget        difference\n');
fprintf('Mass [kg]            %12.2f    %12.2f    %9.3f %%\n', g.mass, B.mass, 100*errM);
lab = 'xyz';
for q = 1:3
    fprintf('CG %s from P [m]      %12.4f    %12.4f    %9.1f mm\n', lab(q), g.cg(q), B.cg(q), 1e3*(g.cg(q) - B.cg(q)));
end
lab = {'Ixx', 'Iyy', 'Izz', 'Iyz'};  ij = [1 1; 2 2; 3 3; 2 3];
for q = 1:4
    fprintf('%s at CG [kg m^2]  %12.4e    %12.4e\n', lab{q}, g.I_cg(ij(q,1), ij(q,2)), B.I_cg(ij(q,1), ij(q,2)));
end
fprintf('Inertia tensor at the CG: %.4f %%;  rigid-body mass matrix MO at P: %.4f %%\n', 100*errI, 100*errMO);
fprintf('(CG with the mass lumped on the nodes instead: %.1f mm from Nastran)\n', 1e3*errCGn);
res(end+1) = check('GPWG reference point is P', g.refPoint == M.P_gp, sprintf('reference grid %d', g.refPoint));
res(end+1) = check('Total mass', errM <= tolMass, sprintf('%.1f kg, %.3f %% from the budget', g.mass, 100*errM));
res(end+1) = check('Centre of gravity', errCG <= tolCG, sprintf('%.1f mm from the budget', 1e3*errCG));
res(end+1) = check('Inertia tensor at the CG', errI <= tolInertia, sprintf('%.3f %% from the budget', 100*errI));
res(end+1) = check('Rigid-body mass matrix MO at P', errMO <= tolInertia, sprintf('%.3f %% from the budget', 100*errMO));
res(end+1) = check('Symmetry about the plane x = 0', abs(g.cg(1)) < 1e-3 && ...
                   max(abs([g.I_cg(1,2), g.I_cg(1,3)]))/g.I_cg(1,1) < 1e-4, sprintf('CG x = %.2e m', g.cg(1)), 'WARN');


%% 5. NATURAL FREQUENCIES AND MECHANISMS
nRoots = numel(R.freq);
nMech  = nnz(R.freq < fMechanism | R.eig <= 0);
fprintf('\n==================== 5. FREQUENCIES ====================\n');
fprintf('Modes found: %d (requested %d)\n  mode   f [Hz]      period [s]\n', nRoots, p.analysis.nModes);
for i = 1:min(nRoots, 12), fprintf('  %4d   %9.5f   %9.2f\n', i, R.freq(i), 1/R.freq(i)); end
if nRoots > 12, fprintf('  ...    (highest extracted mode: %.4f Hz)\n', R.freq(end)); end
res(end+1) = check('All requested modes found', nRoots == p.analysis.nModes, sprintf('%d of %d', nRoots, p.analysis.nModes));
res(end+1) = check('No mechanism (zero-frequency mode)', nMech == 0, ...
                   sprintf('%d modes below %.0e Hz, f1 = %.4g Hz', nMech, fMechanism, R.freq(1)));
res(end+1) = check(sprintf('First frequency in %.1f-%.1f Hz', fExpected), ...
                   R.freq(1) >= fExpected(1) && R.freq(1) <= fExpected(2), sprintf('f1 = %.4f Hz', R.freq(1)), 'WARN');
% Hand estimate: with ONE latch per edge the bending moment across an edge
% goes through the latch fold stiffness only, in series with the sandwich:
% the reflector is a cantilever plate with D_eq = 1/(1/D + 1/K_fold).
Deq   = 1/(1/p.tile.D_bend + 1/p.latch.K(5));
Lref  = sqrt(4*B.area/pi);
fHand = 3.52/(2*pi)*sqrt(Deq/(g.mass/B.area*Lref^4));
fprintf(['Hand estimate (cantilever plate, D = %.3g N m in series with K_fold = %.3g N m/rad, length %.1f m):\n' ...
         '  f1 ~ %.3f Hz  -> the first modes are governed by the latch rotational stiffness\n'], ...
        p.tile.D_bend, p.latch.K(5), Lref, fHand);


%% 6. MODAL EFFECTIVE MASS
F = R.meff;
fprintf('\n==================== 6. MODAL EFFECTIVE MASS ====================\n');
fprintf('Cumulative fraction with %d modes:  T1 %.3f  T2 %.3f  T3 %.3f | R1 %.3f  R2 %.3f  R3 %.3f\n', ...
        nRoots, F.sumT(end, :), F.sumR(end, :));
fprintf('(the rest is kept by SDTlib as residual mass at P)\n');
res(end+1) = check('Modes carry most of the inertia about P (>= 80 %)', all(F.sumR(end, :) >= 0.8), ...
                   sprintf('rotations %.2f / %.2f / %.2f', F.sumR(end, :)), 'WARN');


%% 7. MODE SHAPES
% Displacement normal to the reflector of every node (the component that
% changes the RF path). With the nodes on the reflecting face, these are
% the displacements of the reflecting surface itself.
V = R.vec;
[tf, loc] = ismember(M.grid.id, V.id);
assert(all(tf), 'Some grids of the model map are missing in the f06 mode shapes.');
nrm = vla.surf_normal(M.grid.xyz + M.origin_in_paraboloid, p.optics.F);
nShapes = size(V.T, 3);
wN = zeros(numel(M.grid.id), nShapes);
for m = 1:nShapes, wN(:, m) = sum(V.T(loc, :, m).*nrm, 2); end
[~, qLoc] = ismember(M.quad, M.grid.id);
uP = max(abs(V.T(V.id == M.P_gp, :, :)), [], 'all');
res(end+1) = check('Parent node fixed in every mode', uP < 1e-12, sprintf('%.1e', uP));


%% 8. FIGURES
cG1 = vla.pal('g1'); cOr = vla.pal('or'); cRf = vla.pal('rf');
f1 = vla.new_fig(1800, 950);
nP = min(nPlot, nShapes);
tl = tiledlayout(f1, 2, ceil(nP/2), 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'Mode shapes clamped at P (star): displacement normal to the reflecting surface, each mode scaled to its maximum', ...
      'FontWeight', 'bold');
for m = 1:nP
    ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); axis(ax, 'off');
    w = wN(:, m)/max(abs(wN(:, m)));
    patch(ax, 'Faces', qLoc, 'Vertices', M.grid.xyz(:, 1:2), 'FaceVertexCData', w, 'FaceColor', 'interp', 'EdgeColor', 'none');
    plot(ax, 0, 0, 'p', 'MarkerSize', 12, 'MarkerFaceColor', vla.pal('bad'), 'MarkerEdgeColor', 'k');
    colormap(ax, vla.colormaps('diverging'));  clim(ax, [-1 1]);
    title(ax, {sprintf('mode %d:  %.4f Hz', m, R.freq(m)), ...
               sprintf('eff. inertia R1/R2/R3: %.0f / %.0f / %.0f %%', 100*F.fracR(m, :))}, 'FontSize', 10);
end
cb = colorbar(ax, 'eastoutside');  cb.Label.String = 'normal displacement / max';
vla.save_fig(f1, p, '21_fem_modes');

f2 = vla.new_fig(1700, 520);
tl = tiledlayout(f2, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
patch(ax, [0 nRoots+1 nRoots+1 0], fExpected([1 1 2 2]), cG1, 'FaceAlpha', 0.10, 'EdgeColor', 'none');
plot(ax, 1:nRoots, R.freq, '-o', 'Color', cG1, 'LineWidth', 1.5, 'MarkerFaceColor', cG1, 'MarkerSize', 4);
yline(ax, fHand, ':', 'hand estimate f_1', 'Color', vla.pal('gr'));
set(ax, 'YScale', 'log', 'XLim', [0 nRoots+1]);
xlabel(ax, 'mode number');  ylabel(ax, 'frequency [Hz]');
legend(ax, {sprintf('range quoted for the first modes (%.1f-%.1f Hz)', fExpected), 'Nastran, clamped at P'}, 'Location', 'southeast');
title(ax, sprintf('(a) Natural frequencies: f_1 = %.4f Hz', R.freq(1)));
sty = {'-', '--', ':'};  col = {cG1, cOr, cRf};
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
for q = 1:3, plot(ax, 1:nRoots, 100*F.sumT(:, q), sty{q}, 'Color', col{q}, 'LineWidth', 2); end
set(ax, 'XLim', [0 nRoots+1], 'YLim', [0 100]);
xlabel(ax, 'number of modes kept');  ylabel(ax, 'cumulative effective mass [%]');
legend(ax, {'T1 (x)', 'T2 (y)', 'T3 (z, boresight)'}, 'Location', 'southeast');
title(ax, '(b) Translations: share of the mass');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
for q = 1:3, plot(ax, 1:nRoots, 100*F.sumR(:, q), sty{q}, 'Color', col{q}, 'LineWidth', 2); end
set(ax, 'XLim', [0 nRoots+1], 'YLim', [0 100]);
xlabel(ax, 'number of modes kept');  ylabel(ax, 'cumulative effective inertia about P [%]');
legend(ax, {'R1 (about x)', 'R2 (about y)', 'R3 (about z)'}, 'Location', 'southeast');
title(ax, '(c) Rotations about P: share of the inertia');
vla.save_fig(f2, p, '22_fem_modal_mass');


%% 9. SUMMARY
fprintf('\n==================== 9. SUMMARY ====================\n');
for i = 1:numel(res), fprintf('  [%-4s] %-50s %s\n', res(i).status, res(i).name, res(i).detail); end
nFail = nnz(strcmp({res.status}, 'FAIL'));  nWarn = nnz(strcmp({res.status}, 'WARN'));
fprintf('%d checks: %d FAIL, %d WARN.\n', numel(res), nFail, nWarn);
if nFail == 0
    fprintf('The model can be imported in SDTlib: P = grid %d, C = grids %d ... %d (antenna_4_sdtlib.m).\n', ...
            M.P_gp, M.C_gp(1), M.C_gp(end));
end
out = struct('gpwg', g, 'freq', R.freq, 'meff', F, 'checks', res, 'fHand', fHand);
save(fullfile(p.dir.fem, [job '_check.mat']), '-struct', 'out');


function r = check(name, ok, detail, levelIfBad)
% One line of the check list. levelIfBad = 'FAIL' (default) or 'WARN'.
if nargin < 4, levelIfBad = 'FAIL'; end
if ok, st = 'PASS'; else, st = levelIfBad; end
r = struct('name', name, 'status', st, 'detail', detail);
end
