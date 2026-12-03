%% ANTENNA_1_GEOMETRY - step 1: curved hexagonal tiling of the offset reflector
%
% PURPOSE
%   Size the hexagonal tiles of the in-orbit-assembled offset reflector with
%   an INVERSE procedure. The mission fixes (antenna_params.m, group 1):
%       - the equivalent projected aperture   D_eq = 30 m
%       - the focal ratio                      F/D  = 0.7   ->  F = 21 m
%       - the clearance of the lower edge      h_c  = 3 m
%   and this script computes everything else: tile size s, tiling centre,
%   number of tiles and latches, tile curvature, masses. The result is saved
%   in data/antenna_geometry.mat and used by antenna_2_fem.m.
%
% WHY CURVED TILES
%   A flat plate cannot follow the paraboloid: with tiles of ~3 m the
%   flat-facet surface error is ~10 mm RMS, several times the whole surface
%   budget (Section 3). Every tile is therefore the EXACT patch of the
%   paraboloid bounded by its hexagonal outline (a doubly curved shell).
%
% THE DEGREE OF FREEDOM (k, s)
%   With D_eq and h_c fixed there are infinitely many valid layouts (few
%   large tiles or many small ones). For every integer number of rings k the
%   tile size s and the tiling centre are found such that the projected area
%   gives EXACTLY D_eq and the lowest point is EXACTLY at h_c (vla.size_tiling).
%   k is then fixed by the user or chosen against the launcher fairing.
%
% CONVENTIONS
%   Units: SI. Parent paraboloid z = (x^2 + y^2)/(4F), vertex at the origin,
%   axis +z, focus (0, 0, F). Aperture plane z = 0 (front view = projection
%   along the axis); offset towards +y; clearance = distance in y between
%   the axis and the lowest point of the aperture. Tile size: s =
%   flat-to-flat, 2a = 2s/sqrt(3) = corner-to-corner.
%
% INPUT : antenna_params.m          OUTPUT: data/antenna_geometry.mat, figures 01-05

clear;               % figures of earlier runs stay open for comparison (close them by hand)
addpath(fileparts(mfilename('fullpath')));      % the +vla package lives next to this script


%% 1. PARAMETERS
p   = antenna_params();
F   = p.optics.F;  rot = strcmp(p.tiling.orientation, 'vertex-down');
fprintf('==================== 1. PARAMETERS (antenna_params.m) ====================\n');
fprintf('D_eq %.2f m, F/D %.2f -> F = %.2f m, clearance h_c %.2f m\n', ...
        p.optics.D_eq, p.optics.FoverD, F, p.optics.h_c);
fprintf('Tiling %s, k = %s, gap %.0f mm; fairing %.2f m - margin %.2f m = stowage limit %.2f m\n', ...
        p.tiling.orientation, num2str(p.tiling.k_rings), 1e3*p.tiling.gap, p.launcher.D_fairing, ...
        p.launcher.stowMargin, p.launcher.stowLimit);
fprintf('Sandwich %.2f + %.1f + %.2f mm = %.1f mm, areal mass %.2f kg/m^2; latch %.2f kg, 1 per shared edge\n', ...
        1e3*p.tile.t_skin, 1e3*p.tile.t_core, 1e3*p.tile.t_skin, 1e3*p.tile.t_tot, p.tile.arealMass, p.latch.mass);
fprintf('Design frequency %.3f GHz (lambda %.1f mm), surface RMS budget %.1f mm\n', ...
        p.optics.freq/1e9, 1e3*p.optics.lambda, 1e3*p.optics.rmsBudget);


%% 2. INVERSE SIZING FOR EVERY NUMBER OF RINGS
% Geometry of one layout (vla.size_tiling, vla.analyse_layout):
%   * the tiles are laid out as a hexagonal patch of k rings, N = 1+3k(k+1),
%     in the TILING PLANE tangent to the paraboloid at (0, y_c): tiling in a
%     tangent plane keeps all tiles nearly the same size on the surface;
%   * lattice pitch = s + gap; each hexagon (flat-to-flat s) is projected on
%     the paraboloid along the plane normal: the projection bounds the tile;
%   * the front view (projection on z = 0) gives the aperture area and the
%     lowest point.

kList = p.tiling.k_trade(:)';
if isnumeric(p.tiling.k_rings), kList = unique([kList, p.tiling.k_rings]); end
nK = numel(kList);
layouts = cell(nK, 1);
for ik = 1:nK
    [s_k, yc_k] = vla.size_tiling(kList(ik), F, p.optics.D_eq, p.optics.h_c, p.tiling.gap, rot);
    layouts{ik} = vla.analyse_layout(s_k, yc_k, kList(ik), F, p.tiling.gap, rot, 8);
end
fprintf('\nSection 2: %d layouts solved (k = %s).\n', nK, mat2str(kList));


%% 3. WHY CURVED TILES: error of a flat-facet reflector
% For every tile the BEST flat plate (least-squares plane through the exact
% patch) is fitted; the reflector value is the area-weighted RMS over the
% tiles. Gain loss (Ruze): G/G0 = exp(-(4 pi eps/lambda)^2), with the normal
% error used as path error (slightly conservative).

fprintf('\n==================== 3. FLAT TILES vs BUDGET ====================\n');
fprintf('   k     N   s[m]   flat RMS worst tile[mm]   flat RMS reflector[mm]   Ruze loss[dB]\n');
for ik = 1:nK
    Lk = layouts{ik};
    layouts{ik}.ruzeFlat_dB = 10*log10(exp(1))*(4*pi*Lk.flatRMS_refl/p.optics.lambda)^2;
    fprintf('%4d %5d %6.3f %18.1f %24.1f %20.2f\n', Lk.k, Lk.N, Lk.s, 1e3*max(Lk.flatRMS), ...
            1e3*Lk.flatRMS_refl, layouts{ik}.ruzeFlat_dB);
end
fprintf('-> Flat tiles exceed the %.1f mm budget on their own: the tiles are curved.\n', 1e3*p.optics.rmsBudget);


%% 4. CHOICE OF THE NUMBER OF RINGS
% Fewer, larger tiles: fewer latches and robotic operations, fewer molds,
% stiffer assembly; but deeper shells and larger parts. Hard limit: the
% largest 3-D corner chord of a tile must fit the fairing minus the margin.
% k_rings = number -> imposed by the user (checked); 'auto' -> smallest
% admissible k.

kk = kList(:);  NN = cellfun(@(L) L.N, layouts);
ss = cellfun(@(L) L.s, layouts);  ccFlat = cellfun(@(L) L.cc, layouts);
chordMax = cellfun(@(L) max(L.chord), layouts);
depthMax = cellfun(@(L) max(L.depth), layouts);  depthMin = cellfun(@(L) min(L.depth), layouts);
latches  = cellfun(@(L) L.nEdges, layouts);  shapes = cellfun(@(L) L.nShapes, layouts);
flatW = cellfun(@(L) max(L.flatRMS), layouts);  flatR = cellfun(@(L) L.flatRMS_refl, layouts);
massRefl = cellfun(@(L) p.tile.arealMass*L.Asurf + p.latch.mass*L.nEdges, layouts);
massTile = cellfun(@(L) p.tile.arealMass*max(L.Asurf_tile), layouts);
admissible = chordMax <= p.launcher.stowLimit;
if ischar(p.tiling.k_rings) && strcmp(p.tiling.k_rings, 'auto')
    iSel = find(admissible, 1, 'first');
    assert(~isempty(iSel), 'No k in p.tiling.k_trade gives tiles that fit the fairing.');
    selRule = 'automatic (smallest k that fits the fairing)';
else
    iSel = find(kk == p.tiling.k_rings, 1);
    selRule = 'imposed in antenna_params.m';
    if ~admissible(iSel)
        warning('k = %d: the tiles (%.2f m) do not fit the stowage limit (%.2f m).', ...
                kk(iSel), chordMax(iSel), p.launcher.stowLimit);
    end
end
trade = table(kk, NN, ss, ccFlat, chordMax, cellfun(@(L) L.yc, layouts), latches, 1e3*depthMax, ...
              shapes, massTile, massRefl, admissible, 'VariableNames', {'k', 'N_tiles', 's_m', ...
              'corner2a_m', 'chordMax_m', 'yc_m', 'latches', 'depthMax_mm', 'distinct_shapes', ...
              'tileMassMax_kg', 'reflectorMass_kg', 'fits_fairing'});
fprintf('\n==================== 4. DECISION TABLE ====================\n');
fprintf('All rows: D_eq = %.2f m, lowest point at h_c = %.2f m, gap %.0f mm, 1 latch per shared edge\n', ...
        p.optics.D_eq, p.optics.h_c, 1e3*p.tiling.gap);
fprintf('  k    N   s[m]  2a[m]  chord[m]  latches  depth[mm]  shapes  m_tile[kg]  m_refl[kg]  stow\n');
for ik = 1:nK
    if admissible(ik), st = 'OK'; else, st = 'NO'; end
    if ik == iSel, mk = '  <== selected'; else, mk = ''; end
    fprintf('%3d %4d %6.3f %6.3f %8.3f %8d %10.1f %7d %10.1f %11.0f   %s%s\n', kk(ik), NN(ik), ss(ik), ...
            ccFlat(ik), chordMax(ik), latches(ik), 1e3*depthMax(ik), shapes(ik), massTile(ik), massRefl(ik), st, mk);
end
fprintf('Selection: %s -> k = %d (%d tiles).\n', selRule, kk(iSel), NN(iSel));
L = layouts{iSel};  G = L.G;  s = L.s;  a = L.a;


%% 5. SELECTED TILE
% Planform = regular hexagon in the tiling plane (what the robot grabs, what
% the latches line up on). Curved shell = its projection on the paraboloid.
%   chord: largest 3-D corner distance (stowage); depth: peak-to-valley from
%   the plane of the corners (mold depth); radii: principal radii of
%   curvature, R_mer = 2F(1+rho^2)^(3/2), R_hoop = 2F(1+rho^2)^(1/2), rho = r/2F
%   (doubly curved, not developable); shapes: mirror pairs about x = 0 share
%   the geometry.
fprintf('\n==================== 5. SELECTED TILE (k = %d) ====================\n', L.k);
fprintf('Flat-to-flat s / side a / corner-to-corner 2a   %.3f / %.3f / %.3f m\n', L.s, L.a, L.cc);
fprintf('Lattice pitch s + gap                           %.3f m\n', L.pitch);
fprintf('Planform area / curved area                     %.3f / %.3f ... %.3f m^2\n', ...
        L.Ahex, min(L.Asurf_tile), max(L.Asurf_tile));
fprintf('Largest 3-D chord                               %.3f ... %.3f m (limit %.2f m)\n', ...
        min(L.chord), max(L.chord), p.launcher.stowLimit);
fprintf('Shell depth (corner plane)                      %.1f ... %.1f mm\n', 1e3*min(L.depth), 1e3*max(L.depth));
fprintf('Radii of curvature meridional / hoop            %.1f ... %.1f / %.1f ... %.1f m\n', ...
        min(L.Rmer), max(L.Rmer), min(L.Rhoop), max(L.Rhoop));
fprintf('Tile mass (%.2f kg/m^2)                         %.1f ... %.1f kg\n', p.tile.arealMass, ...
        p.tile.arealMass*min(L.Asurf_tile), p.tile.arealMass*max(L.Asurf_tile));
fprintf('Distinct shapes (mirror pairs counted once)     %d of %d tiles\n', L.nShapes, L.N);


%% 6. ASSEMBLED REFLECTOR
% Topology of k rings: N = 1+3k(k+1) tiles, 9k^2+3k shared edges = latches.
% Feed angles from the actual lower / upper edges: theta = 2 atan(y/2F).
% Parent node P (FEM, boom attachment) = centre of the lowest tile.
thetaU = 2*atand(L.yExt(2)/(2*F));  thetaL = 2*atand(L.yExt(1)/(2*F));
theta0 = (thetaU + thetaL)/2;       thetaS = (thetaU - thetaL)/2;
Pnode  = L.centreSurf(L.lowestTile, :);
fprintf('\n==================== 6. ASSEMBLED REFLECTOR ====================\n');
fprintf('Tiles / shared edges = latches     %d / %d\n', L.N, L.nEdges);
fprintf('Projected area / D_eq              %.2f m^2 / %.4f m (target %.2f m)\n', L.Aproj, L.Deq, p.optics.D_eq);
fprintf('Lowest point (clearance) / top     %.4f / %.2f m\n', L.yExt(1), L.yExt(2));
fprintf('Aperture extent x / y              %.2f / %.2f m, centroid y %.2f m\n', diff(L.xExt), diff(L.yExt), L.cyAp);
fprintf('Tiling centre y_c / tilt           %.3f m / %.2f deg\n', L.yc, G.beta);
fprintf('Curved surface / reflector mass    %.1f m^2 / %.0f kg (tiles %.0f + latches %.0f)\n', L.Asurf, ...
        p.tile.arealMass*L.Asurf + p.latch.mass*L.nEdges, p.tile.arealMass*L.Asurf, p.latch.mass*L.nEdges);
fprintf('Depth along the axis               %.2f m; parent paraboloid diameter %.2f m\n', diff(L.zExt), 2*L.rMax);
fprintf('Feed angles theta_U/theta_L        %.2f / %.2f deg; theta_0 %.2f deg, theta* %.2f deg\n', ...
        thetaU, thetaL, theta0, thetaS);
fprintf('Parent node P (lowest tile centre) (%.3f, %.3f, %.3f) m, %.2f m from the focus\n', Pnode, norm(Pnode - [0 0 F]));


%% 7. FIGURES
xtl = arrayfun(@(k, N) sprintf('k = %d\\newline%d tiles', k, N), kk, NN, 'UniformOutput', false);
cOr = vla.pal('or'); cG1 = vla.pal('g1'); cG2 = vla.pal('g2'); cG3 = vla.pal('g3'); cGr = vla.pal('gr'); cTx = vla.pal('tx');

% ---- Figure 01: sizing trade-off over the number of rings
f = vla.new_fig(1400, 880);
tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'loose');
title(tl, sprintf(['Inverse sizing: every layout gives D_{eq} = %.2f m and clearance %.2f m ' ...
                   '(F = %.1f m, F/D = %.2f)'], p.optics.D_eq, p.optics.h_c, F, p.optics.FoverD), 'FontWeight', 'bold');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
yTop = max([chordMax; p.launcher.D_fairing])*1.12;
patch(ax, [kk(1)-0.5, kk(end)+0.5, kk(end)+0.5, kk(1)-0.5], p.launcher.stowLimit*[1 1 0 0] + yTop*[0 0 1 1], ...
      cOr, 'FaceAlpha', 0.08, 'EdgeColor', 'none', 'HandleVisibility', 'off');
plot(ax, kk, chordMax, '-o', 'Color', cG1, 'LineWidth', 2, 'MarkerFaceColor', cG1, 'MarkerSize', 7);
plot(ax, kk, ccFlat, '--s', 'Color', cG2, 'LineWidth', 1.5, 'MarkerFaceColor', cG2, 'MarkerSize', 6);
plot(ax, kk, ss, ':^', 'Color', cGr, 'LineWidth', 1.5, 'MarkerFaceColor', cGr, 'MarkerSize', 6);
yline(ax, p.launcher.D_fairing, '--', sprintf('usable fairing %.1f m', p.launcher.D_fairing), 'Color', cOr, ...
      'LineWidth', 1.5, 'LabelHorizontalAlignment', 'right', 'HandleVisibility', 'off');
yline(ax, p.launcher.stowLimit, '-', sprintf('stowage limit %.1f m', p.launcher.stowLimit), 'Color', cOr, ...
      'LineWidth', 1.5, 'LabelHorizontalAlignment', 'right', 'LabelVerticalAlignment', 'bottom', 'HandleVisibility', 'off');
set(ax, 'XTick', kk, 'XTickLabel', xtl, 'XLim', [kk(1)-0.5, kk(end)+0.5], 'YLim', [0, yTop]);
sel_band(ax, kk(iSel));
ylabel(ax, 'tile dimension [m]');
legend(ax, {'largest 3-D chord (curved)', 'corner-to-corner 2a (planform)', 'flat-to-flat s'}, 'Location', 'southwest');
title(ax, '(a) Tile size vs launcher fairing');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
bc = repmat(cG2, nK, 1);  bc(iSel, :) = cG1;
b = bar(ax, kk, latches, 0.6, 'FaceColor', 'flat', 'EdgeColor', 'none');  b.CData = bc;
for ik = 1:nK
    text(ax, kk(ik), latches(ik), sprintf('%d', latches(ik)), 'HorizontalAlignment', 'center', ...
         'VerticalAlignment', 'bottom', 'FontSize', 10, 'Color', cTx);
end
set(ax, 'XTick', kk, 'XTickLabel', xtl, 'XLim', [kk(1)-0.5, kk(end)+0.5], 'YLim', [0, 1.15*max(latches)]);
ylabel(ax, 'number of latches');
title(ax, '(b) Latches: one per shared edge, 9k^2+3k shared edges');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
plot(ax, kk, 1e3*flatW, '-o', 'Color', cOr, 'LineWidth', 2, 'MarkerFaceColor', cOr, 'MarkerSize', 7);
plot(ax, kk, 1e3*flatR, '--s', 'Color', cOr, 'LineWidth', 1.5, 'MarkerFaceColor', 'w', 'MarkerSize', 6);
yline(ax, 1e3*p.optics.rmsBudget, '-', sprintf('total surface budget %.1f mm', 1e3*p.optics.rmsBudget), ...
      'Color', cG1, 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
set(ax, 'XTick', kk, 'XTickLabel', xtl, 'XLim', [kk(1)-0.5, kk(end)+0.5], 'YLim', [0, 1.15*max(1e3*flatW)]);
sel_band(ax, kk(iSel));
ylabel(ax, 'RMS from the best flat plate [mm]');  xlabel(ax, 'number of rings k and of tiles N');
legend(ax, {'worst tile', 'whole reflector (area-weighted)'}, 'Location', 'northeast');
title(ax, sprintf('(c) Why curved tiles: flat-facet error (Ruze loss %.1f dB at k = %d)', L.ruzeFlat_dB, L.k));
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
plot(ax, kk, 1e3*depthMax, '-o', 'Color', cG1, 'LineWidth', 2, 'MarkerFaceColor', cG1, 'MarkerSize', 7);
plot(ax, kk, 1e3*depthMin, '--s', 'Color', cG2, 'LineWidth', 1.5, 'MarkerFaceColor', cG2, 'MarkerSize', 6);
set(ax, 'XTick', kk, 'XTickLabel', xtl, 'XLim', [kk(1)-0.5, kk(end)+0.5], 'YLim', [0, 1.15*max(1e3*depthMax)]);
sel_band(ax, kk(iSel));
ylabel(ax, 'shell depth from the corner plane [mm]');  xlabel(ax, 'number of rings k and of tiles N');
legend(ax, {'deepest tile', 'shallowest tile'}, 'Location', 'northeast');
title(ax, '(d) Curved tiles: shell depth (mold depth, stacking height)');
vla.save_fig(f, p, '01_sizing_tradeoff');

% ---- Figure 02: the curved tile
f = vla.new_fig(1500, 560);
tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('Selected tile: k = %d, %d tiles, s = %.3f m', L.k, L.N, L.s), 'FontWeight', 'bold');
ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); axis(ax, 'off');
V = vla.hex_vertices(s, rot);
patch(ax, V(:,1), V(:,2), cG3, 'EdgeColor', cG1, 'LineWidth', 1.5);
for e = 1:6
    c = (V(e, :) + V(mod(e, 6) + 1, :))/2;                     % one latch at mid-edge
    plot(ax, c(1), c(2), 's', 'MarkerSize', 8, 'MarkerFaceColor', cOr, 'MarkerEdgeColor', 'k');
end
hl = 0.06*s;
en = mean(V(1:2, :), 1);  en = en/norm(en);
if rot
    vla.dim_line(ax, [-a, 0], [a, 0], [0, -s/2 - 0.35*a], sprintf('2a = %.3f m (corner-to-corner)', 2*a), cTx, hl, 10);
    vla.dim_line(ax, [-a/2, -s/2], [-a/2, s/2], [-0.95*a, 0], sprintf('s = %.3f m (flat-to-flat)', s), cTx, hl, 10);
else
    vla.dim_line(ax, [-s/2, -a/2], [s/2, -a/2], [0, -a*0.75], sprintf('s = %.3f m (flat-to-flat)', s), cTx, hl, 10);
    vla.dim_line(ax, [0, -a], [0, a], [-s*0.78, 0], sprintf('2a = %.3f m', 2*a), cTx, hl, 10);
end
vla.dim_line(ax, V(1, :), V(2, :), 0.32*a*en, sprintf('a = %.3f m', a), cOr, hl, 10);
text(ax, 0, 0.22*a, sprintf('A = %.2f m^2 (planform)', L.Ahex), 'HorizontalAlignment', 'center', ...
     'FontSize', 11, 'FontWeight', 'bold', 'Color', cG1);
text(ax, 0, 0.0, sprintf('depth %.0f - %.0f mm', 1e3*min(L.depth), 1e3*max(L.depth)), ...
     'HorizontalAlignment', 'center', 'FontSize', 10, 'Color', cTx);
text(ax, 0, -0.2*a, '1 latch per edge (mid-edge)', 'HorizontalAlignment', 'center', 'FontSize', 9, 'Color', cOr);
xlim(ax, [-2.1*a, 1.7*a]);  ylim(ax, [-1.7*a, 1.45*a]);
title(ax, '(a) Planform, dimensions and latches');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
[~, iw] = max(L.flatRMS);  ic = L.centreTile;
[~, du] = flat_profile(L, iw, 'ff');  [~, dv] = flat_profile(L, iw, 'cc');
lim = 1e3*max(abs([du; dv]));
patch(ax, [-a a a -a], 1e3*p.optics.rmsBudget*[-1 -1 1 1], cG3, 'FaceAlpha', 0.5, 'EdgeColor', 'none');
[w, d] = flat_profile(L, iw, 'cc'); plot(ax, w, 1e3*d, '-',  'Color', cOr, 'LineWidth', 2);
[w, d] = flat_profile(L, iw, 'ff'); plot(ax, w, 1e3*d, '--', 'Color', cOr, 'LineWidth', 1.5);
[w, d] = flat_profile(L, ic, 'cc'); plot(ax, w, 1e3*d, '-',  'Color', cG1, 'LineWidth', 2);
[w, d] = flat_profile(L, ic, 'ff'); plot(ax, w, 1e3*d, '--', 'Color', cG1, 'LineWidth', 1.5);
xlim(ax, [-a a]);  ylim(ax, [-1.6*lim, 1.25*lim]);
xlabel(ax, 'position along the tile axis [m]');  ylabel(ax, 'paraboloid minus best flat plate [mm]');
legend(ax, {sprintf('\\pm budget %.1f mm', 1e3*p.optics.rmsBudget), 'most curved tile, corner-corner', ...
       'most curved tile, flat-flat', 'centre tile, corner-corner', 'centre tile, flat-flat'}, 'Location', 'south');
title(ax, sprintf('(b) Flat plate error: RMS %.1f - %.1f mm per tile', 1e3*min(L.flatRMS), 1e3*max(L.flatRMS)));
ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); axis(ax, 'off');
for t = 1:L.N
    P = L.outline{t};
    patch(ax, 'XData', P(:,1), 'YData', P(:,2), 'CData', 1e3*L.flatRMS(t), 'FaceColor', 'flat', ...
          'EdgeColor', 'w', 'LineWidth', 0.5);
end
colormap(ax, vla.colormaps('sequential'));
clim(ax, [floor(1e3*min(L.flatRMS)), ceil(1e3*max(L.flatRMS))]);
cb = colorbar(ax, 'eastoutside');  cb.Label.String = 'flat-plate RMS of the tile [mm]';
title(ax, sprintf('(c) Flat-plate RMS per tile (all above the %.1f mm budget)', 1e3*p.optics.rmsBudget));
vla.save_fig(f, p, '02_curved_tile');

% ---- Figure 03: tiling plane and front view of the aperture
f = vla.new_fig(1450, 720);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); axis(ax, 'off');
for t = 1:L.N
    c = L.centres(t, :);
    patch(ax, c(1) + V(:,1), c(2) + V(:,2), vla.ring_colour(L.ring(t)), 'EdgeColor', cG1);
end
hl = 0.025*L.width_u;
vla.dim_line(ax, [-L.width_u/2, 0], [L.width_u/2, 0], [0, -L.width_v/2 - 0.12*L.width_v], ...
             sprintf('%.2f m', L.width_u), cTx, hl, 10);
vla.dim_line(ax, [0, -L.width_v/2], [0, L.width_v/2], [-L.width_u/2 - 0.08*L.width_u, 0], ...
             sprintf('%.2f m', L.width_v), cTx, hl, 10);
xlim(ax, [-0.72, 0.62]*L.width_u);  ylim(ax, [-0.78, 0.6]*L.width_v);
title(ax, {sprintf('(a) Tiling plane, tilted %.1f deg: k = %d, N = %d', G.beta, L.k, L.N), ...
           sprintf('s = %.3f m, gap %.0f mm', L.s, 1e3*L.gap)});
ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); axis(ax, 'off');
for t = 1:L.N
    P = L.outline{t};
    patch(ax, P(:,1), P(:,2), vla.ring_colour(L.ring(t)), 'EdgeColor', cG1);
end
th = linspace(0, 2*pi, 300);
plot(ax, L.cxAp + p.optics.D_eq/2*cos(th), L.cyAp + p.optics.D_eq/2*sin(th), '--', 'Color', cOr, 'LineWidth', 1.5);
plot(ax, L.cxAp, L.cyAp, '+', 'Color', cTx, 'MarkerSize', 10, 'LineWidth', 1.5);
plot(ax, Pnode(1), Pnode(2), 'p', 'MarkerSize', 14, 'MarkerFaceColor', vla.pal('bad'), 'MarkerEdgeColor', 'k');
X = L.xExt;  Y = L.yExt;  W = diff(X);  H = diff(Y);
plot(ax, [X(1) - 0.15*W, X(2) + 0.15*W], [0 0], '-.', 'Color', cGr);
plot(ax, 0, 0, 'o', 'MarkerFaceColor', cOr, 'MarkerEdgeColor', 'k', 'MarkerSize', 7);
text(ax, 0.02*W, -0.035*H, 'paraboloid axis (feed, bus)', 'Color', cTx, 'FontSize', 9, 'VerticalAlignment', 'top');
text(ax, Pnode(1) + 0.03*W, Pnode(2), 'P', 'Color', vla.pal('bad'), 'FontSize', 11, 'FontWeight', 'bold');
hl = 0.022*W;
vla.dim_line(ax, [X(1), Y(1)], [X(2), Y(1)], [0, -0.1*H - Y(1)], sprintf('x-extent %.2f m', W), cTx, hl, 10);
vla.dim_line(ax, [X(1), Y(1)], [X(1), Y(2)], [-0.09*W, 0], sprintf('y-extent %.2f m', H), cTx, hl, 10);
vla.dim_line(ax, [X(2), 0], [X(2), Y(1)], [0.07*W, 0], sprintf('h_c = %.2f m', L.yExt(1)), cOr, 0.6*hl, 10);
text(ax, L.cxAp, Y(2) + 0.06*H, sprintf('dashed: equivalent circle D_{eq} = %.2f m (same area)', L.Deq), ...
     'HorizontalAlignment', 'center', 'Color', cOr, 'FontSize', 10);
xlim(ax, [X(1) - 0.2*W, X(2) + 0.25*W]);  ylim(ax, [-0.22*H, Y(2) + 0.12*H]);
title(ax, {'(b) Front view (projection along the axis), P = parent node', ...
           sprintf('A_{proj} = %.1f m^2, D_{eq} = %.2f m', L.Aproj, L.Deq)});
vla.save_fig(f, p, '03_front_views');

% ---- Figure 04: side view (plane x = 0)
f = vla.new_fig(1100, 900);
ax = axes(f); hold(ax, 'on'); axis(ax, 'equal'); box(ax, 'off');
ylo = L.yExt(1);  yhi = L.yExt(2);
yy = linspace(-6, yhi + 3, 400);
plot(ax, yy.^2/(4*F), yy, '--', 'Color', cGr, 'LineWidth', 1);
plot(ax, [-2, F + 8], [0 0], ':', 'Color', cGr);
for t = 1:L.N
    P = L.outline{t};
    patch(ax, P(:,3), P(:,2), vla.ring_colour(L.ring(t)), 'EdgeColor', cG1, 'FaceAlpha', 0.35, 'LineWidth', 0.5);
end
for y = [ylo, L.yc, yhi]                    % rays: lower edge, tiling centre, upper edge
    zr = y^2/(4*F);
    plot(ax, [F, zr], [0, y], '-', 'Color', cG2, 'LineWidth', 1);
    plot(ax, [zr, F + 6], [y, y], '-', 'Color', cG2, 'LineWidth', 1);
    patch(ax, F + 6 + [0 -0.8 -0.8], y + [0 0.35 -0.35], cG2, 'EdgeColor', 'none');
end
patch(ax, F + [-0.6 0.6 0.6 -0.6], [-0.8 -0.8 0.8 0.8], cOr, 'EdgeColor', 'k');
text(ax, F + 0.9, -1.4, 'bus + feed at the focus', 'Color', cOr, 'FontSize', 10);
text(ax, F + 6.3, (ylo + yhi)/2, 'to Earth', 'Color', cG1, 'FontSize', 10, 'VerticalAlignment', 'middle');
plot(ax, Pnode(3), Pnode(2), 'p', 'MarkerSize', 16, 'MarkerFaceColor', vla.pal('bad'), 'MarkerEdgeColor', 'k');
text(ax, Pnode(3) + 0.8, Pnode(2) + 0.6, {'P: parent node', '(boom attachment)'}, 'Color', vla.pal('bad'), ...
     'FontSize', 10, 'FontWeight', 'bold');
hl = 0.9;
vla.dim_line(ax, [0, 0], [F, 0], [0, -4.5], sprintf('F = %.1f m', F), cTx, hl, 11);
vla.dim_line(ax, [0, ylo], [0, yhi], [-4.5, 0], sprintf('aperture %.2f m', yhi - ylo), cTx, hl, 11);
vla.dim_line(ax, [0, 0], [0, ylo], [-1.8, 0], sprintf('h_c = %.2f m', ylo), cOr, 0.5, 10);
zlo = ylo^2/(4*F);  zhi = yhi^2/(4*F);
vla.dim_line(ax, [zlo, yhi + 1.5], [zhi, yhi + 1.5], [0, 1.5], sprintf('depth %.2f m', zhi - zlo), cTx, hl, 10);
txt = {sprintf('F/D = %.2f  (D_{eq} = %.0f m)', p.optics.FoverD, p.optics.D_eq), ...
       sprintf('\\theta_U = %.1f deg,  \\theta_L = %.1f deg', thetaU, thetaL), ...
       sprintf('\\theta_0 = %.1f deg,  \\theta^* = %.1f deg', theta0, thetaS), ...
       sprintf('feed-to-surface %.1f ... %.1f m', F + ylo^2/(4*F), F + yhi^2/(4*F)), ...
       sprintf('P at y = %.2f m, %.1f m from the focus', Pnode(2), norm(Pnode - [0 0 F]))};
for i = 1:numel(txt)
    text(ax, F + 9, yhi - 1 - 1.6*(i - 1), txt{i}, 'FontSize', 10, 'HorizontalAlignment', 'right', ...
         'VerticalAlignment', 'top', 'Color', cTx);
end
xlabel(ax, 'z, along the paraboloid axis [m]');  ylabel(ax, 'y [m]');
title(ax, sprintf('Side view (plane x = 0): %d curved tiles, s = %.3f m', L.N, L.s));
xlim(ax, [-7, F + 10]);  ylim(ax, [-7, yhi + 5]);
vla.save_fig(f, p, '04_side_view');

% ---- Figure 05: 3-D view of the assembled curved reflector
f = vla.new_fig(1300, 900);
ax = axes(f); hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on'); box(ax, 'on');
[gx, gy] = meshgrid(linspace(L.xExt(1) - 3, L.xExt(2) + 3, 41), linspace(-4, L.yExt(2) + 3, 41));
surf(ax, gx, gx.^2/(4*F) + gy.^2/(4*F), gy, 'FaceColor', [0.85 0.85 0.85], 'FaceAlpha', 0.12, ...
     'EdgeColor', [0.6 0.6 0.6], 'EdgeAlpha', 0.15, 'FaceLighting', 'none');
nv = size(L.mesh{1}, 1);  nq = size(L.meshQuad, 1);
Vall = zeros(L.N*nv, 3);  Fall = zeros(L.N*nq, 4);  Call = zeros(L.N*nq, 3);
for t = 1:L.N
    Vall((t-1)*nv + (1:nv), :) = L.mesh{t};
    Fall((t-1)*nq + (1:nq), :) = L.meshQuad + (t-1)*nv;
    Call((t-1)*nq + (1:nq), :) = repmat(vla.ring_colour(L.ring(t)), nq, 1);
end
patch(ax, 'Faces', Fall, 'Vertices', Vall(:, [1 3 2]), 'FaceVertexCData', Call, 'FaceColor', 'flat', ...
      'EdgeColor', 'none', 'FaceLighting', 'gouraud', 'AmbientStrength', 0.45, 'DiffuseStrength', 0.7, ...
      'SpecularStrength', 0.25);
for t = 1:L.N
    P = L.outline{t};
    plot3(ax, P([1:end 1], 1), P([1:end 1], 3), P([1:end 1], 2), '-', 'Color', cG1, 'LineWidth', 0.6);
end
plot3(ax, [0 0], [0 F + 6], [0 0], '-.', 'Color', cGr, 'LineWidth', 1);
bsz = 1.2;
[cxb, cyb, czb] = ndgrid([-1 1]*bsz, [-1 1]*bsz, [-1 1]*bsz);
Vb = [cxb(:), F + cyb(:), czb(:)];
Fb = [1 2 4 3; 5 6 8 7; 1 2 6 5; 3 4 8 7; 1 3 7 5; 2 4 8 6];
patch(ax, 'Faces', Fb, 'Vertices', Vb, 'FaceColor', cOr, 'EdgeColor', 'k', 'FaceLighting', 'flat');
plot3(ax, Pnode(1), Pnode(3), Pnode(2), 'p', 'MarkerSize', 16, 'MarkerFaceColor', vla.pal('bad'), 'MarkerEdgeColor', 'k');
text(ax, 0, F + 1.5, -2.2, 'bus + feed (focus)', 'Color', cOr, 'FontSize', 10, 'FontWeight', 'bold');
text(ax, Pnode(1) + 1, Pnode(3), Pnode(2) - 1.2, 'P', 'Color', vla.pal('bad'), 'FontSize', 12, 'FontWeight', 'bold');
xlabel(ax, 'x [m]');  ylabel(ax, 'z, paraboloid axis [m]');  zlabel(ax, 'y [m]');
view(ax, 140, 22);  axis(ax, 'tight');
camlight(ax, 'headlight');  light(ax, 'Position', [-1 2 3], 'Style', 'infinite');  material(ax, 'dull');
set(ax, 'GridAlpha', 0.12);
title(ax, sprintf('Assembled reflector: %d curved tiles, D_{eq} = %.2f m, h_c = %.2f m, F = %.0f m, P = parent node', ...
      L.N, L.Deq, L.yExt(1), F));
vla.save_fig(f, p, '05_3d_view');
if p.out.saveFigures, fprintf('\nFigures 01-05 saved in %s\n', p.dir.figures); end


%% 8. SAVE THE GEOMETRY FOR THE NEXT STEPS
% The parameters that define the geometry are stored with it: antenna_2_fem.m
% compares them with antenna_params.m and re-runs this step if they changed.
geo.L      = L;
geo.trade  = trade;
geo.params = vla.geometry_inputs(p);
geo.Pnode  = Pnode;
geo.created = char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm'));
if ~exist(p.dir.data, 'dir'), mkdir(p.dir.data); end
save(p.file.geometry, '-struct', 'geo');
fprintf('Geometry saved in %s\n', p.file.geometry);


%% ========================================================================
%  LOCAL FUNCTIONS (plotting only; the geometry is in the +vla package)
%  ========================================================================

function [w, dev] = flat_profile(L, t, along)
% Distance of the paraboloid from the best flat plate of tile t, along the
% tile axis 'ff' (flat-to-flat) or 'cc' (corner-to-corner).
if strcmp(along, 'ff'), w = linspace(-L.s/2, L.s/2, 101)'; dirv = [1 0];
else, w = linspace(-L.a, L.a, 101)'; dirv = [0 1]; end
if L.rot, dirv = dirv([2 1]); end            % the two axes swap with the orientation
P   = vla.to_surface(L.centres(t, :) + w*dirv, L.G);
dev = (P - L.planeMu(t, :))*L.planeN(t, :)';
end


function sel_band(ax, k)
% Light vertical band behind the selected k.
yl = ax.YLim;
h = patch(ax, k + 0.18*[-1 1 1 -1], yl([1 1 2 2]), vla.pal('g3'), 'FaceAlpha', 0.6, ...
          'EdgeColor', 'none', 'HandleVisibility', 'off');
uistack(h, 'bottom');
ax.YLim = yl;
end
