%% ANTENNA_2_FEM - step 2: Nastran model of the tiled reflector, ready for SDTlib
%
% PURPOSE
%   Build the finite element model of the reflector ALONE (no boom) from the
%   geometry of step 1: 91 curved sandwich tiles joined by ONE latch per
%   shared edge, clamped at ONE node (the parent node P). Write the Nastran
%   deck, run SOL 103 (normal modes) and prepare the files for SDTlib.
%
% MODEL (details in the help of vla.build_fem)
%   * Tiles: CQUAD4 + PCOMP (CFRP skin / Al honeycomb / CFRP skin, MAT8).
%     The shell NODES lie ON THE PARABOLOID, i.e. on the reflecting face of
%     the front skin; the laminate is behind them (PCOMP Z0 = -t_tot). The
%     node coordinates are the nominal reflecting surface and the node
%     displacements are the displacements of the reflecting surface.
%   * Latches: one per shared edge, at mid-edge. The two latch nodes sit at
%     MID-THICKNESS (t_tot/2 behind the face), joined by a 6-DOF CBUSH; each
%     is tied by an RBE2 to the edge nodes of its tile within the latch
%     bracket. Through the RBE2 arm and the offset laminate, the latch loads
%     act in the mid-plane of the sandwich, as in the real joint: no
%     spurious moment (verified in antenna_fem_verification.m).
%   * Parent node P = grid 1 = centre of the lowest tile, at the origin of
%     the FEM frame, rigid with the nodes of the boom fitting (RBE2).
%     Child nodes C = grids 2...N = centres of the other tiles.
%
% RULES OF THE SDTlib WORKSHOP (Part II) applied in vla.write_bdf
%   one clamped node only, small-field format, MEFFMASS(ALL,GRID=P),
%   VECTOR(SORT1,REAL)=ALL, PARAM GRDPNT=P, COUPMASS=1, POST=0, EIGRL.
%
% INPUT : antenna_params.m, data/antenna_geometry.mat (re-created if stale)
% OUTPUT: fem/<job>.bdf, .f06, <job>_sdt.f06 (compact copy for SDTlib),
%         <job>_model.mat (node map), figures 20 and 24

clear;               % figures of earlier runs stay open for comparison (close them by hand)
addpath(fileparts(mfilename('fullpath')));


%% 1. PARAMETERS AND GEOMETRY
% If the geometry file is missing or was made with other parameters, step 1
% is run first (it overwrites the workspace, so the parameters are re-read).
p = antenna_params();
if ~isfile(p.file.geometry) || ~isequal(load(p.file.geometry, 'params').params, vla.geometry_inputs(p))
    fprintf('Geometry missing or out of date: running antenna_1_geometry.m first.\n\n');
    run(fullfile(fileparts(mfilename('fullpath')), 'antenna_1_geometry.m'));
    p = antenna_params();
end
geo = load(p.file.geometry);
job = p.analysis.jobName;
if ~exist(p.dir.fem, 'dir'), mkdir(p.dir.fem); end
fprintf('==================== 1. INPUTS ====================\n');
fprintf('Geometry of %s: k = %d, N = %d tiles, s = %.4f m, y_c = %.4f m, F = %.2f m\n', ...
        geo.created, geo.L.k, geo.L.N, geo.L.s, geo.L.yc, geo.L.F);
fprintf('Job %s, mesh nSub = %d, %d modes\n', job, p.mesh.nSub, p.analysis.nModes);


%% 2. FINITE ELEMENT MODEL
fem = vla.build_fem(geo, p);
B = fem.budget;
fprintf('\n==================== 2. MODEL ====================\n');
fprintf('Mesh: %d nodes and %d CQUAD4 per tile, element size %.3f m -> %d grids, %d CQUAD4\n', ...
        fem.nnT, fem.neT, fem.mesh.hEl, fem.mesh.nGrid, fem.mesh.nQuad);
fprintf('Reference surface: nodes on the %s (PCOMP Z0 = %s)\n', ...
        ifelse(strcmp(p.fem.nodeSurface, 'face'), 'reflecting face (paraboloid)', 'mid-surface'), ...
        ifelse(isempty(fem.Z0), '-t/2 default', sprintf('%.4f m', fem.Z0)));
fprintf('Latches: %d (1 per shared edge), nodes at %s, bracket +-%.3f m (%d edge nodes per tile)\n', ...
        fem.nLatch, ifelse(strcmp(p.fem.latchLevel, 'mid'), 'mid-thickness', 'the face'), ...
        fem.mesh.bracketHalfWidth, 2*fem.mesh.nFoot + 1);
fprintf('         gap on the curved surface %.1f ... %.1f mm\n', 1e3*fem.gapOnSurface);
fprintf('Parent node P = grid %d at (%.3f, %.3f, %.3f) m (paraboloid frame); fitting RBE2 to %d nodes (r = %.3f m)\n', ...
        fem.P_gp, fem.origin_in_paraboloid, numel(fem.hubDep), fem.mesh.fittingRadius);
fprintf('Child nodes C = grids %d ... %d (tile centres)\n', fem.C_gp(1), fem.C_gp(end));
fprintf('Mass budget: tiles %.0f kg (%.1f m^2 x %.2f kg/m^2) + latches %.0f kg = %.1f kg\n', ...
        B.mTiles, B.area, p.tile.arealMass, B.mLatches, B.mass);
fprintf('Centre of gravity from P: (%.3f, %.3f, %.3f) m\n', B.cg);
fprintf('Sandwich bending stiffness D = %.3g N m, latch fold stiffness %.3g N m/rad\n', p.tile.D_bend, p.latch.K(5));


%% 3. NASTRAN DECK
bdfFile = fullfile(p.dir.fem, [job '.bdf']);
info = vla.write_bdf(fem, p, bdfFile);
d = dir(bdfFile);
fprintf('\n==================== 3. DECK ====================\n');
fprintf('%s (%.1f MB): %d GRID, %d CQUAD4, %d CBUSH, %d RBE2, %d CONM2, %d CORD2R\n', d.name, d.bytes/1e6, ...
        info.nGrid, info.nQuad, info.nCBUSH, info.nRBE2, info.nCONM2, fem.nLatch);
fem.params_all = p;                                   % full parameter set used for this model
save(fullfile(p.dir.fem, [job '_model.mat']), '-struct', 'fem');
fprintf('Model map saved in %s_model.mat\n', job);


%% 4. FIGURES
cG1 = vla.pal('g1'); cG2 = vla.pal('g2'); cG3 = vla.pal('g3'); cOr = vla.pal('or');
cRed = vla.pal('bad'); cTx = vla.pal('tx'); cGr = vla.pal('gr'); cRf = vla.pal('rf');
L = geo.L;  G = L.G;  rot = L.rot;  origin = fem.origin_in_paraboloid;
Lx = fem.latch_xyz;

% ---- Figure 20: the model (front view with numbering, 3-D mesh)
f = vla.new_fig(1700, 850);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf(['FEM of the reflector: %d tiles, %d CQUAD4, %d latches (1 per shared edge), ' ...
      'clamped at P = grid %d'], fem.N, fem.mesh.nQuad, fem.nLatch, fem.P_gp), 'FontWeight', 'bold');
ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); box(ax, 'on');
Vt = vla.hex_vertices(L.s, rot);
for t = 1:fem.N
    Pc = vla.to_surface(fem.tile.uv(t, :) + Vt, G) - origin;
    patch(ax, Pc(:,1), Pc(:,2), cG3, 'EdgeColor', cG1, 'LineWidth', 0.8);
    text(ax, fem.tile.centre(t,1), fem.tile.centre(t,2), sprintf('%d', t), 'HorizontalAlignment', 'center', ...
         'FontSize', 8, 'Color', cTx);
end
Pc = vla.to_surface(fem.tile.uv(1, :) + Vt, G) - origin;
patch(ax, Pc(:,1), Pc(:,2), cRed, 'FaceAlpha', 0.35, 'EdgeColor', cRed, 'LineWidth', 1.5);
hLat = plot(ax, Lx(:,1), Lx(:,2), 's', 'MarkerSize', 4, 'MarkerFaceColor', cOr, 'MarkerEdgeColor', 'none');
hP   = plot(ax, 0, 0, 'p', 'MarkerSize', 16, 'MarkerFaceColor', cRed, 'MarkerEdgeColor', 'k');
hAx  = plot(ax, -origin(1), -origin(2), 'o', 'MarkerSize', 7, 'MarkerFaceColor', cTx, 'MarkerEdgeColor', 'k');
xlabel(ax, 'x_{FEM} [m]');  ylabel(ax, 'y_{FEM} [m]');
legend(ax, [hP, hLat, hAx], {sprintf('parent node P (grid %d, tile 1)', fem.P_gp), ...
       sprintf('latches (%d)', fem.nLatch), 'paraboloid axis (focus behind it)'}, 'Location', 'northoutside', 'NumColumns', 3);
title(ax, {'(a) Front view. Number = tile = grid of its centre node', ...
           sprintf('children C = grids %d ... %d', fem.C_gp(1), fem.C_gp(end))});
ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on'); box(ax, 'on');
Vall = reshape(permute(fem.Xf, [1 3 2]), [], 3);
Fall = cell2mat(arrayfun(@(t) fem.Ql + (t-1)*fem.nnT, (1:fem.N)', 'UniformOutput', false));
patch(ax, 'Faces', Fall, 'Vertices', Vall(:, [1 3 2]), 'FaceColor', cG3, 'EdgeColor', cG1, 'EdgeAlpha', 0.35, 'LineWidth', 0.3);
plot3(ax, Lx(:,1), Lx(:,3), Lx(:,2), 's', 'MarkerSize', 3, 'MarkerFaceColor', cOr, 'MarkerEdgeColor', 'none');
plot3(ax, fem.tile.centre(2:end,1), fem.tile.centre(2:end,3), fem.tile.centre(2:end,2), '.', 'Color', cTx, 'MarkerSize', 9);
plot3(ax, 0, 0, 0, 'p', 'MarkerSize', 16, 'MarkerFaceColor', cRed, 'MarkerEdgeColor', 'k');
ff = fem.focus_fem;
plot3(ax, ff(1), ff(3), ff(2), 'o', 'MarkerSize', 8, 'MarkerFaceColor', cOr, 'MarkerEdgeColor', 'k');
text(ax, ff(1), ff(3) + 0.8, ff(2) - 1.5, 'focus', 'Color', cOr, 'FontWeight', 'bold');
xlabel(ax, 'x_{FEM} [m]');  ylabel(ax, 'z_{FEM} (axis) [m]');  zlabel(ax, 'y_{FEM} [m]');
view(ax, 205, 18);
title(ax, {'(b) Shell mesh (nodes on the reflecting face), latches (orange), children (dots), P (star)', ...
           sprintf('%d grids, element size %.2f m, total mass %.0f kg', fem.mesh.nGrid, fem.mesh.hEl, B.mass)});
vla.save_fig(f, p, '20_fem_model');

% ---- Figure 24: one latch in detail (true scale)
% Local frame of the latch: xi across the gap, eta along the edge, zeta =
% reflector normal, origin on the reflecting face at mid-gap.
e  = find(fem.latch_tiles(:,1) == 1, 1);          % a latch of the parent tile
Le = fem.latch(e);
t  = p.tile;
O  = Le.Xp + strcmp(p.fem.latchLevel, 'mid')*(t.t_tot/2)*Le.ez;     % face, mid-gap
loc = @(X) [(X - O)*Le.ex', (X - O)*Le.ey', (X - O)*Le.ez'];
[~, rA] = ismember(Le.footA, fem.grid.id);  [~, rB] = ismember(Le.footB, fem.grid.id);
XA = loc(fem.grid.xyz(rA, :) + origin);  XB = loc(fem.grid.xyz(rB, :) + origin);
XL = loc(Le.Xp);
iM = fem.mesh.nFoot + 1;                          % mid-edge node in the foot lists
zN = XA(iM, 3);                                   % level of the shell nodes (0 = face)
zFace = zN + strcmp(p.fem.nodeSurface, 'mid')*t.t_tot/2;   % reflecting face
f = vla.new_fig(1500, 600);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('Latch %d between tiles %d and %d (true scale): where the nodes and the latch are', ...
      e, fem.latch_tiles(e,1), fem.latch_tiles(e,2)), 'FontWeight', 'bold');
ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); box(ax, 'on');
gx = [XA(iM,1), XB(iM,1)];                        % tile edges (xi of the mid-edge nodes)
xw = 0.07;
layers = [0, t.t_skin; t.t_skin, t.t_skin + t.t_core; t.t_skin + t.t_core, t.t_tot];
cols = {cG2, [0.93 0.91 0.84], cG2};
for side = [-1 1]
    if side < 0, x0 = -xw; x1 = gx(1); else, x0 = gx(2); x1 = xw; end
    for q = 1:3
        z0 = zFace - layers(q, 1);  z1 = zFace - layers(q, 2);
        patch(ax, 1e3*[x0 x1 x1 x0], 1e3*[z0 z0 z1 z1], cols{q}, 'EdgeColor', cGr, 'LineWidth', 0.5);
    end
end
plot(ax, 1e3*[-xw xw], 1e3*(zFace - t.t_tot/2)*[1 1], '--', 'Color', cGr, 'LineWidth', 1);
plot(ax, 1e3*[XA(iM,1) XL(1)], 1e3*[XA(iM,3) XL(3)], '-', 'Color', cOr, 'LineWidth', 2);
plot(ax, 1e3*[XB(iM,1) XL(1)], 1e3*[XB(iM,3) XL(3)], '-', 'Color', cOr, 'LineWidth', 2);
hN = plot(ax, 1e3*[XA(iM,1) XB(iM,1)], 1e3*[XA(iM,3) XB(iM,3)], 'o', 'MarkerSize', 9, ...
          'MarkerFaceColor', cG1, 'MarkerEdgeColor', 'k');
hL = plot(ax, 1e3*XL(1), 1e3*XL(3), 's', 'MarkerSize', 12, 'MarkerFaceColor', cOr, 'MarkerEdgeColor', 'k');
plot(ax, 1e3*[-xw xw], 1e3*zFace*[1 1], '-', 'Color', cRf, 'LineWidth', 1.5);
text(ax, -1e3*xw + 2, 1e3*zFace + 2, 'reflecting face (paraboloid)', 'Color', cRf, 'FontSize', 9, 'VerticalAlignment', 'bottom');
text(ax, -1e3*xw + 2, 1e3*(zFace - t.t_tot/2) + 1, 'mid-plane of the sandwich', 'Color', cGr, 'FontSize', 9, ...
     'VerticalAlignment', 'bottom');
text(ax, 1e3*XL(1), 1e3*XL(3) - 3, {'latch: 2 coincident nodes', '+ CBUSH (6 DOF)'}, 'Color', cOr, ...
     'FontSize', 9, 'HorizontalAlignment', 'center', 'VerticalAlignment', 'top', 'FontWeight', 'bold');
text(ax, 1e3*(gx(1) - 0.035), 1e3*(zFace - t.t_tot - 0.004), sprintf('tile %d', fem.latch_tiles(e,1)), ...
     'HorizontalAlignment', 'center', 'FontSize', 10);
text(ax, 1e3*(gx(2) + 0.035), 1e3*(zFace - t.t_tot - 0.004), sprintf('tile %d', fem.latch_tiles(e,2)), ...
     'HorizontalAlignment', 'center', 'FontSize', 10);
vla.dim_line(ax, 1e3*[gx(1), zFace + 0.008], 1e3*[gx(2), zFace + 0.008], [0 3], ...
             sprintf('gap %.0f mm', 1e3*diff(gx)), cTx, 2, 9);
vla.dim_line(ax, 1e3*[xw - 0.006, zFace], 1e3*[xw - 0.006, zFace - t.t_tot], [5 0], ...
             sprintf('%.1f mm', 1e3*t.t_tot), cTx, 2, 9);
legend(ax, [hN, hL], {'shell nodes (mid-edge)', 'latch nodes'}, 'Location', 'southoutside', 'NumColumns', 2);
xlabel(ax, '\xi, across the gap [mm]');  ylabel(ax, '\zeta, normal to the reflector [mm]');
xlim(ax, 1e3*[-xw xw]);  ylim(ax, 1e3*[zFace - t.t_tot - 0.012, zFace + 0.016]);
title(ax, {'(a) Section across the gap', 'orange = RBE2 arms: latch load applied at mid-thickness'});
ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); box(ax, 'on'); grid(ax, 'on');
eta = [XA(:,2); XB(:,2)];  ew = max(abs(eta)) + 0.1;
% patch(ax, [-0.6 gx(1) gx(1) -0.6], [-ew -ew ew ew], cG3, 'EdgeColor', cG1);
% patch(ax, [gx(2) 0.6 0.6 gx(2)], [-ew -ew ew ew], cG3, 'EdgeColor', cG1);
tA_G = fem.latch_tiles(e, 1);  tB_G = fem.latch_tiles(e, 2);
PA = loc(vla.to_surface(fem.tile.uv(tA_G, :) + Vt, G));
PB = loc(vla.to_surface(fem.tile.uv(tB_G, :) + Vt, G));
patch(ax, PA(:,1), PA(:,2), cG3, 'EdgeColor', cG1);
patch(ax, PB(:,1), PB(:,2), cG3, 'EdgeColor', cG1);
for i = 1:size(XA, 1)
    plot(ax, [XL(1) XA(i,1)], [XL(2) XA(i,2)], '-', 'Color', cOr, 'LineWidth', 1.2);
    plot(ax, [XL(1) XB(i,1)], [XL(2) XB(i,2)], '-', 'Color', cOr, 'LineWidth', 1.2);
end
plot(ax, [XA(:,1); XB(:,1)], [XA(:,2); XB(:,2)], 'o', 'MarkerSize', 8, 'MarkerFaceColor', cG1, 'MarkerEdgeColor', 'k');
plot(ax, XL(1), XL(2), 's', 'MarkerSize', 12, 'MarkerFaceColor', cOr, 'MarkerEdgeColor', 'k');
vla.dim_line(ax, [0.25, XA(iM,2)], [0.25, XA(end,2)], [0.12 0], sprintf('bracket %.2f m', fem.mesh.bracketHalfWidth), cTx, 0.03, 9);
xlim(ax, [-0.6 0.6]);  ylim(ax, [-ew ew]);
xlabel(ax, '\xi, across the gap [m]');  ylabel(ax, '\eta, along the edge [m]');
title(ax, {'(b) Plan view: RBE2 bracket on each tile edge', sprintf('%d edge nodes per tile, element size %.2f m', ...
      2*fem.mesh.nFoot + 1, fem.mesh.hEl)});
vla.save_fig(f, p, '24_fem_latch_detail');


%% 5. RUN NASTRAN (SOL 103)
% Licence from 27000@licensec7: ISAE network or VPN required.
if p.analysis.runNastran
    fprintf('\n==================== 5. NASTRAN ====================\n');
    nas = vla.run_nastran(bdfFile, p);
    fprintf('Nastran ran for %.0f s: %s.f06, %.1f MB, no FATAL message\n', nas.time, job, nas.MB);

    %% 6. COMPACT f06 FOR SDTlib
    % The full f06 (mode shapes of all grids) stays for the checks and for
    % the surface performance. SDTlib gets <job>_sdt.f06 with only P and C
    % (same data, ~80x faster to import, see vla.write_compact_f06).
    tC = tic;
    nSdt = vla.write_compact_f06(nas.f06, fullfile(p.dir.fem, [job '_sdt.f06']), [fem.P_gp; fem.C_gp]);
    d = dir(fullfile(p.dir.fem, [job '_sdt.f06']));
    fprintf('%s: %.2f MB, mode shapes of %d grids (P and C), written in %.0f s\n', d.name, d.bytes/1e6, nSdt, toc(tC));
    fprintf('Next: antenna_3_check.m (sanity checks), antenna_4_sdtlib.m (SDTlib).\n');
else
    fprintf('\np.analysis.runNastran = false: deck written, Nastran not run.\n');
end


function out = ifelse(c, a, b)
if c, out = a; else, out = b; end
end
