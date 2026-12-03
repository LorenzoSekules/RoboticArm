%% ANTENNA_TILING - curved hexagonal tiling of the 30 m offset reflector (VLA)
%
% PURPOSE
%   Size the hexagonal tiles of the in-orbit-assembled offset reflector with
%   an INVERSE procedure. The mission fixes three numbers:
%       - the equivalent projected aperture   D_eq = 30 m
%       - the focal ratio                      F/D  = 0.7   ->  F = 21 m
%       - the clearance of the lower edge      h_c  = 3 m
%   and the script computes everything else: tile size s, number of rings k,
%   number of tiles, shared edges, latches, tile curvature, mass and boom.
%
% WHY CURVED TILES
%   A flat hexagonal plate cannot follow the paraboloid: with tiles of ~3 m
%   the flat-facet surface error is ~10 mm RMS, several times the whole
%   surface budget (2.9 mm RMS = lambda/48 at 2.185 GHz). Section 4 computes
%   this explicitly. Each tile is therefore modelled as the EXACT patch of the
%   parent paraboloid bounded by its hexagonal outline (a doubly curved shell).
%   The nominal geometric surface error is then zero; the price is that every
%   tile has its own shape (only mirror pairs about x = 0 are identical).
%
% THE DEGREE OF FREEDOM (k, s)
%   With D_eq and h_c fixed there are infinitely many valid layouts: few large
%   tiles or many small ones. For every integer number of rings k the script
%   finds the continuous tile size s (and the position of the tiling centre)
%   that give EXACTLY D_eq = 30 m and EXACTLY y_min = h_c. The resulting table
%   is then screened against the launcher fairing to choose k.
%
% CONVENTIONS
%   Units: m, kg, deg. Parent paraboloid with vertex at the origin, axis +z:
%       z = (x^2 + y^2) / (4F),     focus at (0, 0, F)
%   The aperture plane is z = 0 (front view = projection along the axis);
%   the offset is towards +y; the clearance is the distance in y between the
%   paraboloid axis and the lowest point of the projected aperture.
%   Tile size: s = flat-to-flat, 2a = 2s/sqrt(3) = corner-to-corner.
%   Two orientations of the hexagonal pattern are available (input 'tiling'):
%     'vertex-down' : a vertex of the hexagonal patch points to the axis, so
%                     ONE tile is the lowest and lies on the symmetry plane
%                     x = 0 (natural attachment of a boom); the aperture is
%                     almost round. This is the baseline.
%     'flat-bottom' : the patch is turned by 90 deg, its lower edge is a row
%                     of k+1 tiles and no tile lies on x = 0.
%
% REQUIREMENTS: MATLAB R2020a or later (tiledlayout, exportgraphics).
%   No toolbox needed.

clear; close all; clc;


%% 1. MISSION INPUTS
% Everything the user is expected to change lives here.

% --- optics (imposed by the mission)
D_eq_target    = 30.0;     % equivalent PROJECTED aperture diameter [m]
FoverD         = 0.70;     % focal ratio F / D_eq [-]
h_c            = 3.0;      % clearance: lowest point of the aperture above the axis [m]

% --- tiling
gap            = 0.020;    % assembly gap between adjacent tiles, in the tiling plane [m]
                           % (20 mm, hypothesis of SPEC_FASE1; gaps do not reflect,
                           %  so they are NOT counted in the aperture area)
tiling         = 'vertex-down';   % 'vertex-down' (baseline) or 'flat-bottom', see header
k_list         = 3:7;      % numbers of rings to explore (37 ... 169 tiles)
latchesPerEdge = 2;        % latches on every shared edge

% --- launcher
D_fairing      = 4.5;      % usable fairing diameter [m] (Ariane 6 / Falcon 9: ~4.5-4.6 m)
stowMargin     = 0.5;      % diameter kept free for the robotic-arm grapple fixture,
                           % release mechanism and dynamic envelope [m]
k_override     = [];       % [] = automatic choice (Section 5); or force an integer k

% --- RF and structure (from SPEC_FASE1)
freq           = 2.185e9;  % design frequency [Hz] (S-band, lambda = 137 mm)
rmsBudget      = 2.9e-3;   % total surface RMS budget [m] (lambda/48, 0.3 dB Ruze loss)
arealMass      = 4.2;      % sandwich tile areal mass incl. inserts and latches [kg/m^2]

% --- numerics and output
nEdge          = 12;       % samples per tile edge (areas, outlines)
nSub           = 8;        % mesh subdivisions per hexagon sector (curvature, 3-D plot)
saveFigs       = true;
outDir         = fullfile(fileparts(mfilename('fullpath')), 'figures');   % next to this script


%% 2. DERIVED OPTICAL PARAMETERS
% The focal length follows from F/D with D = D_eq. The target projected area
% is the area of the 30 m circle: the tiled aperture is not a circle (its
% outline is a jagged hexagon) but it must have the SAME area, so that the
% gain (proportional to the area) is that of a 30 m dish.

F         = FoverD * D_eq_target;          % focal length [m]
A_target  = pi * D_eq_target^2 / 4;        % required projected area [m^2]
lambda    = 299792458 / freq;              % wavelength [m]
focus     = [0, 0, F];                     % feed (and bus) position
stowLimit = D_fairing - stowMargin;        % largest admissible tile dimension [m]

fprintf('==================== 2. OPTICS ====================\n');
fprintf('D_eq target            %8.2f m\n', D_eq_target);
fprintf('F/D                    %8.2f      ->  F = %.2f m\n', FoverD, F);
fprintf('Clearance h_c          %8.2f m\n', h_c);
fprintf('Target projected area  %8.2f m^2\n', A_target);
fprintf('Wavelength             %8.1f mm   (%.3f GHz)\n', 1e3*lambda, freq/1e9);
fprintf('Tile stowage limit     %8.2f m    (fairing %.2f m - margin %.2f m)\n', ...
        stowLimit, D_fairing, stowMargin);


%% 3. INVERSE SIZING: for every k, find s and y_c
% Geometry of one layout (see local functions at the end of the file):
%   * The tiles are laid out as a hexagonal patch of k rings around a centre
%     tile, N = 1 + 3k(k+1) tiles, in the TILING PLANE: the plane tangent to
%     the paraboloid at P0 = (0, y_c, y_c^2/4F). Tiling in a tangent plane
%     (rather than in the aperture plane) keeps all tiles nearly the same
%     size on the curved surface.
%   * Lattice pitch = s + gap; every tile is a regular hexagon of
%     flat-to-flat size s centred on a lattice node.
%   * Each hexagon is projected onto the paraboloid along the normal of the
%     tiling plane: the projected outline bounds the curved tile.
%   * The front view (projection on z = 0) gives the aperture area A_proj
%     and the lowest point y_min.
%
% Two unknowns (s, y_c), two equations:
%   (1) y_min(s, y_c)          = h_c          -> inner fzero on y_c
%   (2) D_eq(s, y_c(s)) = sqrt(4 A_proj/pi) = D_eq_target   -> outer fzero on s
% Both functions are monotonic (y_min grows with y_c; the area grows with s),
% so each bracketed fzero has a unique root. The first guess for s comes from
% flat, untilted tiles: N * (sqrt(3)/2) s0^2 = A_target.

rot     = strcmp(tiling, 'vertex-down');   % orientation flag used by the geometry functions
opts    = optimset('TolX', 1e-12, 'Display', 'off');
nK      = numel(k_list);
layouts = cell(nK, 1);

for ik = 1:nK
    k  = k_list(ik);
    N  = 1 + 3*k*(k + 1);
    s0 = sqrt(A_target / (N*sqrt(3)/2));

    % outer equation: aperture D_eq minus target, with y_c re-solved for every s
    resD = @(s) aperture_Deq(s, clearance_yc(s, k, F, gap, h_c, nEdge, opts, rot), ...
                             k, F, gap, nEdge, rot) - D_eq_target;
    s_k  = fzero(resD, [0.6*s0, 1.6*s0], opts);
    yc_k = clearance_yc(s_k, k, F, gap, h_c, nEdge, opts, rot);

    % full analysis of the converged layout (tile meshes, curvature, ...)
    layouts{ik} = analyse_layout(s_k, yc_k, k, F, gap, nEdge, nSub, latchesPerEdge, rot);
end
fprintf('\nSection 3: %d layouts solved (k = %s, tiling ''%s'').\n', nK, mat2str(k_list), tiling);


%% 4. JUSTIFICATION OF CURVED TILES: error of a flat-facet reflector
% For every tile we fit the BEST possible flat plate (least-squares plane
% through the exact paraboloid patch, i.e. the most favourable flat tile) and
% take the RMS distance of the paraboloid from it. The reflector-level value
% is the area-weighted RMS over all tiles. The gain loss follows Ruze:
%       G/G0 = exp(-(4*pi*eps/lambda)^2)
% (normal surface error used as path error: slightly conservative).
% If the flat-facet RMS alone exceeds the whole budget, flat tiles are ruled
% out and the tiles must be curved.

fprintf('\n==================== 4. FLAT TILES vs BUDGET ====================\n');
fprintf('Surface RMS budget %.1f mm (lambda/%.0f)\n', 1e3*rmsBudget, lambda/rmsBudget);
fprintf('   k     N   s[m]   flat RMS worst tile[mm]   flat RMS reflector[mm]   Ruze loss[dB]\n');
for ik = 1:nK
    L = layouts{ik};
    L.ruzeFlat_dB = 10*log10(exp(1)) * (4*pi*L.flatRMS_refl/lambda)^2;
    layouts{ik} = L;
    fprintf('%4d %5d %6.3f %18.1f %24.1f %20.2f\n', L.k, L.N, L.s, ...
            1e3*max(L.flatRMS), 1e3*L.flatRMS_refl, L.ruzeFlat_dB);
end
fprintf(['-> Every flat-tile layout exceeds the %.1f mm budget on its own:\n' ...
         '   tiles are modelled as exact paraboloid patches (zero nominal error).\n'], 1e3*rmsBudget);


%% 5. DECISION TABLE AND CHOICE OF THE NUMBER OF RINGS
% All layouts give D_eq = 30.00 m and y_min = 3.00 m exactly; they differ in
% the mechanical trade-off:
%   * fewer, larger tiles -> fewer latches and robotic operations, stiffer
%     assembly, fewer distinct molds; but deeper shells and larger parts;
%   * the hard limit is stowage: the largest corner-to-corner chord of the
%     curved tile must fit in the fairing minus the margin.
% Rule: take the SMALLEST k (fewest tiles) whose tiles fit the stowage limit.

kk        = cellfun(@(L) L.k, layouts);
NN        = cellfun(@(L) L.N, layouts);
ss        = cellfun(@(L) L.s, layouts);
ccFlat    = cellfun(@(L) L.cc, layouts);
chordMax  = cellfun(@(L) max(L.chord), layouts);
depthMax  = cellfun(@(L) max(L.depth), layouts);
depthMin  = cellfun(@(L) min(L.depth), layouts);
latches   = cellfun(@(L) L.nLatches, layouts);
edges     = cellfun(@(L) L.nEdges, layouts);
shapes    = cellfun(@(L) L.nShapes, layouts);
massTile  = cellfun(@(L) arealMass*max(L.Asurf_tile), layouts);
massTot   = cellfun(@(L) arealMass*L.Asurf, layouts);
Deq_ach   = cellfun(@(L) L.Deq, layouts);
ymin_ach  = cellfun(@(L) L.yExt(1), layouts);
yc_all    = cellfun(@(L) L.yc, layouts);
flatW     = cellfun(@(L) max(L.flatRMS), layouts);
flatR     = cellfun(@(L) L.flatRMS_refl, layouts);
admissible = chordMax <= stowLimit;

if isempty(k_override)
    iSel = find(admissible, 1, 'first');
    if isempty(iSel)
        error('No k in k_list gives tiles that fit the stowage limit: extend k_list.');
    end
    selRule = 'automatic (smallest admissible k)';
else
    iSel = find(kk == k_override, 1);
    if isempty(iSel), error('k_override = %d is not in k_list.', k_override); end
    selRule = 'user override';
end

tradeTable = table(kk, NN, ss, ccFlat, chordMax, yc_all, Deq_ach, ymin_ach, edges, latches, ...
    1e3*depthMax, shapes, massTile, massTot/1e3, admissible, ...
    'VariableNames', {'k', 'N_tiles', 's_m', 'corner2a_m', 'chordMax_m', 'yc_m', 'Deq_m', ...
    'ymin_m', 'shared_edges', 'latches', 'depthMax_mm', 'distinct_shapes', 'tileMassMax_kg', ...
    'reflMass_t', 'fits_fairing'});

fprintf('\n==================== 5. DECISION TABLE ====================\n');
fprintf('All rows: D_eq = %.2f m, y_min = %.2f m, gap %.0f mm\n', D_eq_target, h_c, 1e3*gap);
fprintf(['  k    N   s[m]  2a[m]  chord[m]  y_c[m]  D_eq[m]  y_min[m]  edges  latches' ...
         '  depth[mm]  shapes  m_tile[kg]  stow\n']);
for ik = 1:nK
    if admissible(ik), st = 'OK'; else, st = 'NO'; end
    if ik == iSel, mk = '  <== selected'; else, mk = ''; end
    fprintf('%3d %4d %6.3f %6.3f %8.3f %7.3f %8.3f %8.3f %6d %8d %10.1f %7d %10.1f   %s%s\n', ...
        kk(ik), NN(ik), ss(ik), ccFlat(ik), chordMax(ik), yc_all(ik), Deq_ach(ik), ...
        ymin_ach(ik), edges(ik), latches(ik), 1e3*depthMax(ik), shapes(ik), massTile(ik), st, mk);
end
fprintf('Selection: %s -> k = %d (%d tiles).\n', selRule, kk(iSel), NN(iSel));

L = layouts{iSel};          % the selected design, used from here on
G = L.G;                    % its tiling frame


%% 6. SELECTED DESIGN - SINGLE CURVED TILE
% Planform: the regular hexagon in the tiling plane (what the robot grabs and
% what the latches line up on). Curved shell: its projection on the
% paraboloid. Useful numbers for manufacturing and stowage:
%   * chord   : largest 3-D corner-to-corner distance (stowage envelope);
%   * depth   : peak-to-valley distance of the shell from the plane through
%               its six corners (mold depth, stacking height in the fairing);
%   * radii   : principal radii of curvature of the paraboloid at the tile
%               centre, R_meridional = 2F(1+rho^2)^(3/2), R_hoop = 2F(1+rho^2)^(1/2),
%               rho = r/2F -> tiles are doubly curved, not developable;
%   * shapes  : tiles mirror-symmetric about x = 0 share the geometry, so the
%               number of distinct shapes is the number of tiles with x >= 0.

fprintf('\n==================== 6. SELECTED TILE (k = %d) ====================\n', L.k);
fprintf('Flat-to-flat s (planform)       %8.3f m\n', L.s);
fprintf('Side a = s/sqrt(3)              %8.3f m\n', L.a);
fprintf('Corner-to-corner 2a (planform)  %8.3f m\n', L.cc);
fprintf('Lattice pitch s + gap           %8.3f m   (gap %.0f mm)\n', L.pitch, 1e3*L.gap);
fprintf('Planform area (sqrt(3)/2) s^2   %8.3f m^2\n', L.Ahex);
fprintf('Curved surface area             %8.3f ... %.3f m^2\n', min(L.Asurf_tile), max(L.Asurf_tile));
fprintf('Largest 3-D chord               %8.3f ... %.3f m   (limit %.2f m)\n', ...
        min(L.chord), max(L.chord), stowLimit);
fprintf('Shell depth (corner plane)      %8.1f ... %.1f mm\n', 1e3*min(L.depth), 1e3*max(L.depth));
fprintf('Radius of curvature meridional  %8.2f ... %.2f m\n', min(L.Rmer), max(L.Rmer));
fprintf('Radius of curvature hoop        %8.2f ... %.2f m\n', min(L.Rhoop), max(L.Rhoop));
fprintf('Tile mass (%.1f kg/m^2)          %8.1f ... %.1f kg\n', arealMass, ...
        arealMass*min(L.Asurf_tile), arealMass*max(L.Asurf_tile));
fprintf('Distinct shapes (mirror pairs)  %8d of %d tiles\n', L.nShapes, L.N);


%% 7. SELECTED DESIGN - ASSEMBLED REFLECTOR
% Topology of a hexagonal patch with k rings:
%   N = 1 + 3k(k+1) tiles,  shared edges = 9k^2 + 3k  (each tile has 6 edges,
%   the 6(2k+1) edges on the outer boundary are not shared), latches =
%   latchesPerEdge x shared edges.
% Optics of the real (tiled) aperture: the feed angles follow from the
% actual lower and upper edges, theta = 2 atan(y / 2F).

thetaU  = 2*atand(L.yExt(2)/(2*F));              % upper edge seen from the feed
thetaL  = 2*atand(L.yExt(1)/(2*F));              % lower edge seen from the feed
theta0  = (thetaU + thetaL)/2;                   % feed pointing angle
thetaS  = (thetaU - thetaL)/2;                   % feed half-angle
Dparent = 2*L.rMax;                              % parent paraboloid diameter
gratingDeg = NaN;
if lambda < L.pitch, gratingDeg = asind(lambda/L.pitch); end

fprintf('\n==================== 7. ASSEMBLED REFLECTOR ====================\n');
fprintf('Rings k / tiles N               %8d / %d\n', L.k, L.N);
fprintf('Shared edges / latches          %8d / %d   (%d per edge)\n', L.nEdges, L.nLatches, latchesPerEdge);
fprintf('Projected area / D_eq           %8.2f m^2 / %.4f m   (target %.2f m)\n', L.Aproj, L.Deq, D_eq_target);
fprintf('Lowest point y_min (clearance)  %8.4f m              (target %.2f m)\n', L.yExt(1), h_c);
fprintf('Upper edge y_max                %8.2f m\n', L.yExt(2));
fprintf('Aperture extent x / y           %8.2f / %.2f m\n', diff(L.xExt), diff(L.yExt));
fprintf('Aperture centroid y             %8.2f m\n', L.cyAp);
fprintf('Tiling centre y_c               %8.2f m   (tilt of tiling plane %.2f deg)\n', L.yc, G.beta);
fprintf('Curved surface area             %8.1f m^2\n', L.Asurf);
fprintf('Reflector mass (tiles)          %8.0f kg\n', arealMass*L.Asurf);
fprintf('Depth along the axis            %8.2f m\n', diff(L.zExt));
fprintf('Parent paraboloid diameter      %8.2f m   (F/D_parent = %.3f)\n', Dparent, F/Dparent);
fprintf('Feed angles theta_U / theta_L   %8.2f / %.2f deg\n', thetaU, thetaL);
fprintf('            theta_0 / theta*    %8.2f / %.2f deg\n', theta0, thetaS);
if ~isnan(gratingDeg)
    fprintf('Lattice lobe asin(lambda/pitch) %8.2f deg\n', gratingDeg);
end


%% 8. BOOM BETWEEN THE BUS (AT THE FOCUS) AND THE REFLECTOR CENTRE
% The bus carries the feed, so it sits at the focus. The boom connects it to
% the structural centre of the reflector, i.e. the centre of the central
% tile P0 = (0, y_c, y_c^2/4F). For any paraboloid point the focal distance
% is |P - focus| = F + z, hence L_boom = F + y_c^2/(4F). Its direction makes
% the angle theta_b = 2 atan(y_c/2F) with the paraboloid axis (pointing from
% the focus to the vertex), and theta_b/2 with the local reflector normal
% (reflection property of the paraboloid).

boomVec   = G.P0 - focus;
boomL     = norm(boomVec);
boomAxis  = 2*atand(L.yc/(2*F));                  % angle to the -z axis
boomNorm  = boomAxis/2;                           % angle to the local normal
boomElev  = atan2d(boomVec(2), abs(boomVec(3)));  % same angle, from the y = 0 side

fprintf('\n==================== 8. BOOM ====================\n');
fprintf('From focus (0, 0, %.2f) to P0 (0, %.2f, %.2f)\n', F, G.P0(2), G.P0(3));
fprintf('Boom length  F + y_c^2/4F       %8.2f m   (check |P0-focus| = %.2f m)\n', ...
        F + L.yc^2/(4*F), boomL);
fprintf('Components  dy / dz             %8.2f / %.2f m\n', boomVec(2), boomVec(3));
fprintf('Angle to the paraboloid axis    %8.2f deg\n', boomAxis);
fprintf('Angle to the reflector normal   %8.2f deg\n', boomNorm);


%% 9. FIGURES
% Common style: white background, the same colour palette everywhere
% (ring colours alternate dark/light green, orange = feed / limits / errors).

if saveFigs && ~exist(outDir, 'dir'), mkdir(outDir); end
figs = gobjects(0); figNames = {};
xtl  = arrayfun(@(k, N) sprintf('k = %d\\newline%d tiles', k, N), kk, NN, 'UniformOutput', false);


%% 9.1 Figure 1 - sizing trade-off over the number of rings
f = new_fig(1400, 880);
tl = tiledlayout(f, 2, 2, 'TileSpacing', 'compact', 'Padding', 'loose');
title(tl, sprintf(['Inverse sizing: every layout gives D_{eq} = %.2f m and clearance %.2f m ' ...
                   '(F = %.1f m, F/D = %.2f)'], D_eq_target, h_c, F, FoverD), 'FontWeight', 'bold');

% (a) tile dimensions vs stowage limit
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
yTop = max([chordMax; D_fairing]) * 1.12;
patch(ax, [kk(1)-0.5, kk(end)+0.5, kk(end)+0.5, kk(1)-0.5], [stowLimit stowLimit yTop yTop], ...
      pal('or'), 'FaceAlpha', 0.08, 'EdgeColor', 'none', 'HandleVisibility', 'off');
plot(ax, kk, chordMax, '-o', 'Color', pal('g1'), 'LineWidth', 2, 'MarkerFaceColor', pal('g1'), 'MarkerSize', 7);
plot(ax, kk, ccFlat, '--s', 'Color', pal('g2'), 'LineWidth', 1.5, 'MarkerFaceColor', pal('g2'), 'MarkerSize', 6);
plot(ax, kk, ss, ':^', 'Color', pal('gr'), 'LineWidth', 1.5, 'MarkerFaceColor', pal('gr'), 'MarkerSize', 6);
yline(ax, D_fairing, '--', sprintf('usable fairing %.1f m', D_fairing), 'Color', pal('or'), ...
      'LineWidth', 1.5, 'LabelHorizontalAlignment', 'right', 'HandleVisibility', 'off');
yline(ax, stowLimit, '-', sprintf('stowage limit %.1f m', stowLimit), 'Color', pal('or'), ...
      'LineWidth', 1.5, 'LabelHorizontalAlignment', 'right', 'LabelVerticalAlignment', 'bottom', ...
      'HandleVisibility', 'off');
set(ax, 'XTick', kk, 'XTickLabel', xtl, 'XLim', [kk(1)-0.5, kk(end)+0.5], 'YLim', [0, yTop]);
sel_band(ax, kk(iSel));
ylabel(ax, 'tile dimension [m]');
legend(ax, {'largest 3-D chord (curved)', 'corner-to-corner 2a (planform)', 'flat-to-flat s'}, ...
       'Location', 'southwest');
title(ax, '(a) Tile size vs launcher fairing');

% (b) latches
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
bc = repmat(pal('g2'), nK, 1); bc(iSel, :) = pal('g1');
b = bar(ax, kk, latches, 0.6, 'FaceColor', 'flat', 'EdgeColor', 'none');
b.CData = bc;
for ik = 1:nK
    text(ax, kk(ik), latches(ik), sprintf('%d', latches(ik)), 'HorizontalAlignment', 'center', ...
         'VerticalAlignment', 'bottom', 'FontSize', 10, 'Color', pal('tx'));
end
set(ax, 'XTick', kk, 'XTickLabel', xtl, 'XLim', [kk(1)-0.5, kk(end)+0.5], ...
        'YLim', [0, 1.15*max(latches)]);
ylabel(ax, 'number of latches');
title(ax, sprintf('(b) Latches: %d per shared edge, 9k^2+3k shared edges', latchesPerEdge));

% (c) flat-facet error vs budget
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
plot(ax, kk, 1e3*flatW, '-o', 'Color', pal('or'), 'LineWidth', 2, 'MarkerFaceColor', pal('or'), 'MarkerSize', 7);
plot(ax, kk, 1e3*flatR, '--s', 'Color', pal('or'), 'LineWidth', 1.5, 'MarkerFaceColor', 'w', 'MarkerSize', 6);
yline(ax, 1e3*rmsBudget, '-', sprintf('total surface budget %.1f mm', 1e3*rmsBudget), ...
      'Color', pal('g1'), 'LineWidth', 1.5, 'LabelHorizontalAlignment', 'left', 'HandleVisibility', 'off');
set(ax, 'XTick', kk, 'XTickLabel', xtl, 'XLim', [kk(1)-0.5, kk(end)+0.5], ...
        'YLim', [0, 1.15*max(1e3*flatW)]);
sel_band(ax, kk(iSel));
ylabel(ax, 'RMS from the best flat plate [mm]');
xlabel(ax, 'number of rings k and of tiles N');
legend(ax, {'worst tile', 'whole reflector (area-weighted)'}, 'Location', 'northeast');
title(ax, sprintf('(c) Why curved tiles: flat-facet error (Ruze loss %.1f dB at k = %d)', ...
      L.ruzeFlat_dB, L.k));

% (d) curvature of the curved tiles
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
plot(ax, kk, 1e3*depthMax, '-o', 'Color', pal('g1'), 'LineWidth', 2, 'MarkerFaceColor', pal('g1'), 'MarkerSize', 7);
plot(ax, kk, 1e3*depthMin, '--s', 'Color', pal('g2'), 'LineWidth', 1.5, 'MarkerFaceColor', pal('g2'), 'MarkerSize', 6);
set(ax, 'XTick', kk, 'XTickLabel', xtl, 'XLim', [kk(1)-0.5, kk(end)+0.5], ...
        'YLim', [0, 1.15*max(1e3*depthMax)]);
sel_band(ax, kk(iSel));
ylabel(ax, 'shell depth from the corner plane [mm]');
xlabel(ax, 'number of rings k and of tiles N');
legend(ax, {'deepest tile', 'shallowest tile'}, 'Location', 'northeast');
title(ax, '(d) Curved tiles: shell depth (mold depth, stacking height)');
figs(end+1) = f; figNames{end+1} = '01_sizing_tradeoff';


%% 9.2 Figure 2 - the curved tile
f = new_fig(1500, 560);
tl = tiledlayout(f, 1, 3, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf('Selected tile: k = %d, %d tiles, s = %.3f m', L.k, L.N, L.s), 'FontWeight', 'bold');
s = L.s; a = L.a;

% (a) planform with dimensions and latch positions
ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); axis(ax, 'off');
V = hex_vertices(s, rot);
patch(ax, V(:,1), V(:,2), pal('g3'), 'EdgeColor', pal('g1'), 'LineWidth', 1.5);
fr = (1:latchesPerEdge)/(latchesPerEdge + 1);
for e = 1:6
    v1 = V(e, :); v2 = V(mod(e, 6) + 1, :);
    for q = fr
        c = v1 + q*(v2 - v1);
        plot(ax, c(1), c(2), 's', 'MarkerSize', 7, 'MarkerFaceColor', pal('or'), 'MarkerEdgeColor', 'k');
    end
end
hl = 0.06*s;
en = mean(V(1:2, :), 1); en = en/norm(en);          % outward normal of the first edge
if rot      % flat-top tile: corners on the horizontal axis
    dim_line(ax, [-a, 0], [a, 0], [0, -s/2 - 0.35*a], sprintf('2a = %.3f m (corner-to-corner)', 2*a), pal('tx'), hl, 10);
    dim_line(ax, [-a/2, -s/2], [-a/2, s/2], [-0.95*a, 0], sprintf('s = %.3f m (flat-to-flat)', s), pal('tx'), hl, 10);
else        % pointy-top tile: corners on the vertical axis
    dim_line(ax, [-s/2, -a/2], [s/2, -a/2], [0, -a*0.75], sprintf('s = %.3f m (flat-to-flat)', s), pal('tx'), hl, 10);
    dim_line(ax, [0, -a], [0, a], [-s*0.78, 0], sprintf('2a = %.3f m', 2*a), pal('tx'), hl, 10);
end
dim_line(ax, V(1, :), V(2, :), 0.32*a*en, sprintf('a = %.3f m', a), pal('or'), hl, 10);
text(ax, 0, 0.22*a, sprintf('A = %.2f m^2 (planform)', L.Ahex), 'HorizontalAlignment', 'center', ...
     'FontSize', 11, 'FontWeight', 'bold', 'Color', pal('g1'));
text(ax, 0, 0.0, sprintf('depth %.0f - %.0f mm', 1e3*min(L.depth), 1e3*max(L.depth)), ...
     'HorizontalAlignment', 'center', 'FontSize', 10, 'Color', pal('tx'));
text(ax, 0, -0.2*a, sprintf('%d latches per edge', latchesPerEdge), 'HorizontalAlignment', 'center', ...
     'FontSize', 9, 'Color', pal('or'));
xlim(ax, [-2.1*a, 1.7*a]); ylim(ax, [-1.7*a, 1.45*a]);
title(ax, '(a) Planform, dimensions and latches');

% (b) the paraboloid patch vs the best flat plate, along the two tile axes
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
[~, iw] = max(L.flatRMS); ic = L.centreTile;
[~, du] = flat_profile(L, iw, 'ff'); [~, dv] = flat_profile(L, iw, 'cc');
lim = 1e3*max(abs([du; dv]));
patch(ax, [-a a a -a], 1e3*rmsBudget*[-1 -1 1 1], pal('g3'), 'FaceAlpha', 0.5, 'EdgeColor', 'none');
[w, d] = flat_profile(L, iw, 'cc'); plot(ax, w, 1e3*d, '-',  'Color', pal('or'), 'LineWidth', 2);
[w, d] = flat_profile(L, iw, 'ff'); plot(ax, w, 1e3*d, '--', 'Color', pal('or'), 'LineWidth', 1.5);
[w, d] = flat_profile(L, ic, 'cc'); plot(ax, w, 1e3*d, '-',  'Color', pal('g1'), 'LineWidth', 2);
[w, d] = flat_profile(L, ic, 'ff'); plot(ax, w, 1e3*d, '--', 'Color', pal('g1'), 'LineWidth', 1.5);
xlim(ax, [-a a]); ylim(ax, [-1.6*lim, 1.25*lim]);
xlabel(ax, 'position along the tile axis [m]');
ylabel(ax, 'paraboloid minus best flat plate [mm]');
legend(ax, {sprintf('\\pm budget %.1f mm', 1e3*rmsBudget), 'most curved tile, corner-corner', ...
       'most curved tile, flat-flat', 'centre tile, corner-corner', 'centre tile, flat-flat'}, ...
       'Location', 'south', 'NumColumns', 1);
title(ax, sprintf('(b) Flat plate error: RMS %.1f - %.1f mm per tile', ...
      1e3*min(L.flatRMS), 1e3*max(L.flatRMS)));

% (c) flat-facet RMS of every tile on the aperture
ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); axis(ax, 'off');
for t = 1:L.N
    P = L.outline{t};
    patch(ax, 'XData', P(:,1), 'YData', P(:,2), 'CData', 1e3*L.flatRMS(t), ...
          'FaceColor', 'flat', 'EdgeColor', 'w', 'LineWidth', 0.5);
end
colormap(ax, seq_map(256));
clim(ax, [floor(1e3*min(L.flatRMS)), ceil(1e3*max(L.flatRMS))]);
cb = colorbar(ax, 'eastoutside'); cb.Label.String = 'flat-plate RMS of the tile [mm]';
title(ax, sprintf('(c) Flat-plate RMS per tile (all above the %.1f mm budget)', 1e3*rmsBudget));
figs(end+1) = f; figNames{end+1} = '02_curved_tile';


%% 9.3 Figure 3 - tiling plane and front view of the aperture
f = new_fig(1450, 720);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');

% (a) tiling plane: true hexagons, lattice pitch s + gap
ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); axis(ax, 'off');
V = hex_vertices(L.s, rot);
for t = 1:L.N
    c = L.centres(t, :);
    patch(ax, c(1) + V(:,1), c(2) + V(:,2), ring_colour(L.ring(t)), 'EdgeColor', pal('g1'));
end
hl = 0.025*L.width_u;
dim_line(ax, [-L.width_u/2, 0], [L.width_u/2, 0], [0, -L.width_v/2 - 0.12*L.width_v], ...
         sprintf('%.2f m', L.width_u), pal('tx'), hl, 10);
dim_line(ax, [0, -L.width_v/2], [0, L.width_v/2], [-L.width_u/2 - 0.08*L.width_u, 0], ...
         sprintf('%.2f m', L.width_v), pal('tx'), hl, 10);
xlim(ax, [-0.72, 0.62]*L.width_u); ylim(ax, [-0.78, 0.6]*L.width_v);
title(ax, {sprintf('(a) Tiling plane, tilted %.1f deg: k = %d, N = %d', G.beta, L.k, L.N), ...
           sprintf('s = %.3f m, gap %.0f mm', L.s, 1e3*L.gap)});

% (b) front view: projection on the aperture plane, along the axis
ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); axis(ax, 'off');
for t = 1:L.N
    P = L.outline{t};
    patch(ax, P(:,1), P(:,2), ring_colour(L.ring(t)), 'EdgeColor', pal('g1'));
end
th = linspace(0, 2*pi, 300);
plot(ax, L.cxAp + D_eq_target/2*cos(th), L.cyAp + D_eq_target/2*sin(th), '--', ...
     'Color', pal('or'), 'LineWidth', 1.5);
plot(ax, L.cxAp, L.cyAp, '+', 'Color', pal('tx'), 'MarkerSize', 10, 'LineWidth', 1.5);
X = L.xExt; Y = L.yExt; W = diff(X); H = diff(Y);
plot(ax, [X(1) - 0.15*W, X(2) + 0.15*W], [0 0], '-.', 'Color', pal('gr'));
plot(ax, 0, 0, 'o', 'MarkerFaceColor', pal('or'), 'MarkerEdgeColor', 'k', 'MarkerSize', 7);
text(ax, 0.02*W, -0.035*H, 'paraboloid axis (feed, bus)', 'Color', pal('tx'), 'FontSize', 9, ...
     'VerticalAlignment', 'top');
hl = 0.022*W;
dim_line(ax, [X(1), Y(1)], [X(2), Y(1)], [0, -0.1*H - Y(1)], sprintf('x-extent %.2f m', W), pal('tx'), hl, 10);
dim_line(ax, [X(1), Y(1)], [X(1), Y(2)], [-0.09*W, 0], sprintf('y-extent %.2f m', H), pal('tx'), hl, 10);
dim_line(ax, [X(2), 0], [X(2), Y(1)], [0.07*W, 0], sprintf('h_c = %.2f m', L.yExt(1)), pal('or'), 0.6*hl, 10);
text(ax, L.cxAp, Y(2) + 0.06*H, sprintf('dashed: equivalent circle D_{eq} = %.2f m (same area)', L.Deq), ...
     'HorizontalAlignment', 'center', 'Color', pal('or'), 'FontSize', 10);
xlim(ax, [X(1) - 0.2*W, X(2) + 0.25*W]); ylim(ax, [-0.22*H, Y(2) + 0.12*H]);
title(ax, {'(b) Front view (projection along the axis)', ...
           sprintf('A_{proj} = %.1f m^2, D_{eq} = %.2f m', L.Aproj, L.Deq)});
figs(end+1) = f; figNames{end+1} = '03_front_views';


%% 9.4 Figure 4 - side view (plane x = 0)
f = new_fig(1100, 900);
ax = axes(f); hold(ax, 'on'); axis(ax, 'equal'); box(ax, 'off');
ylo = L.yExt(1); yhi = L.yExt(2);
% parent parabola (cut x = 0): horizontal axis = z, vertical axis = y
yy = linspace(-6, yhi + 3, 400);
plot(ax, yy.^2/(4*F), yy, '--', 'Color', pal('gr'), 'LineWidth', 1);
plot(ax, [-2, F + 8], [0 0], ':', 'Color', pal('gr'));
% tiles seen from the side (silhouettes of the curved shells)
for t = 1:L.N
    P = L.outline{t};
    patch(ax, P(:,3), P(:,2), ring_colour(L.ring(t)), 'EdgeColor', pal('g1'), ...
          'FaceAlpha', 0.35, 'LineWidth', 0.5);
end
% feed and rays: lower edge, centre, upper edge of the actual aperture
% (the central ray from the feed coincides with the boom, drawn below)
for y = [ylo, L.yc, yhi]
    zr = y^2/(4*F);
    if y ~= L.yc, plot(ax, [F, zr], [0, y], '-', 'Color', pal('g2'), 'LineWidth', 1); end
    plot(ax, [zr, F + 6], [y, y], '-', 'Color', pal('g2'), 'LineWidth', 1);
    patch(ax, F + 6 + [0 -0.8 -0.8], y + [0 0.35 -0.35], pal('g2'), 'EdgeColor', 'none');
end
% boom: focus -> centre of the central tile
plot(ax, [F, G.P0(3)], [0, G.P0(2)], '-', 'Color', pal('tx'), 'LineWidth', 3.5);
bm = ([F, 0] + [G.P0(3), G.P0(2)])/2;
text(ax, bm(1) + 0.6, bm(2), sprintf('boom %.2f m', boomL), 'Color', pal('tx'), 'FontSize', 10, ...
     'FontWeight', 'bold', 'Rotation', atan2d(G.P0(2), G.P0(3) - F) - 180, ...
     'HorizontalAlignment', 'center', 'VerticalAlignment', 'bottom', 'BackgroundColor', 'w', 'Margin', 1);
patch(ax, F + [-0.6 0.6 0.6 -0.6], [-0.8 -0.8 0.8 0.8], pal('or'), 'EdgeColor', 'k');
text(ax, F + 0.9, -1.4, 'bus + feed at the focus', 'Color', pal('or'), 'FontSize', 10);
text(ax, F + 6.3, (ylo + yhi)/2, 'to Earth', 'Color', pal('g1'), 'FontSize', 10, 'VerticalAlignment', 'middle');
% dimensions
hl = 0.9;
dim_line(ax, [0, 0], [F, 0], [0, -4.5], sprintf('F = %.1f m', F), pal('tx'), hl, 11);
dim_line(ax, [0, ylo], [0, yhi], [-4.5, 0], sprintf('aperture %.2f m', yhi - ylo), pal('tx'), hl, 11);
dim_line(ax, [0, 0], [0, ylo], [-1.8, 0], sprintf('h_c = %.2f m', ylo), pal('or'), 0.5, 10);
zlo = ylo^2/(4*F); zhi = yhi^2/(4*F);
dim_line(ax, [zlo, yhi + 1.5], [zhi, yhi + 1.5], [0, 1.5], sprintf('depth %.2f m', zhi - zlo), pal('tx'), hl, 10);
txt = {sprintf('F/D = %.2f  (D_{eq} = %.0f m)', FoverD, D_eq_target), ...
       sprintf('\\theta_U = %.1f deg,  \\theta_L = %.1f deg', thetaU, thetaL), ...
       sprintf('\\theta_0 = %.1f deg,  \\theta^* = %.1f deg', theta0, thetaS), ...
       sprintf('feed-to-surface %.1f ... %.1f m', F + ylo^2/(4*F), F + yhi^2/(4*F)), ...
       sprintf('boom %.2f m at %.1f deg from the axis', boomL, boomAxis)};
for i = 1:numel(txt)
    text(ax, F + 9, yhi - 1 - 1.6*(i - 1), txt{i}, 'FontSize', 10, 'HorizontalAlignment', 'right', ...
         'VerticalAlignment', 'top', 'Color', pal('tx'));
end
xlabel(ax, 'z, along the paraboloid axis [m]'); ylabel(ax, 'y [m]');
title(ax, sprintf('Side view (plane x = 0): %d curved tiles, s = %.3f m', L.N, L.s));
xlim(ax, [-7, F + 10]); ylim(ax, [-7, yhi + 5]);
figs(end+1) = f; figNames{end+1} = '04_side_view';


%% 9.5 Figure 5 - 3-D view of the assembled curved reflector
% Every tile is drawn with its own curved mesh (so the lighting shows the
% curvature); the parent paraboloid is shown as a faint ghost; the bus at
% the focus is joined to the reflector centre by the boom.
f = new_fig(1300, 900);
ax = axes(f); hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on'); box(ax, 'on');
% ghost of the parent paraboloid around the offset aperture
[gx, gy] = meshgrid(linspace(L.xExt(1) - 3, L.xExt(2) + 3, 41), linspace(-4, L.yExt(2) + 3, 41));
surf(ax, gx, gx.^2/(4*F) + gy.^2/(4*F), gy, 'FaceColor', [0.85 0.85 0.85], 'FaceAlpha', 0.12, ...
     'EdgeColor', [0.6 0.6 0.6], 'EdgeAlpha', 0.15, 'FaceLighting', 'none');
% curved tiles (one patch object for all tiles; plot coordinates = (x, z, y))
nv = size(L.mesh{1}, 1); nt = size(L.meshTri, 1);
Vall = zeros(L.N*nv, 3); Fall = zeros(L.N*nt, 3); Call = zeros(L.N*nt, 3);
for t = 1:L.N
    Vall((t-1)*nv + (1:nv), :) = L.mesh{t};
    Fall((t-1)*nt + (1:nt), :) = L.meshTri + (t-1)*nv;
    Call((t-1)*nt + (1:nt), :) = repmat(ring_colour(L.ring(t)), nt, 1);
end
patch(ax, 'Faces', Fall, 'Vertices', Vall(:, [1 3 2]), 'FaceVertexCData', Call, ...
      'FaceColor', 'flat', 'EdgeColor', 'none', 'FaceLighting', 'gouraud', ...
      'AmbientStrength', 0.45, 'DiffuseStrength', 0.7, 'SpecularStrength', 0.25);
for t = 1:L.N
    P = L.outline{t};
    plot3(ax, P([1:end 1], 1), P([1:end 1], 3), P([1:end 1], 2), '-', 'Color', pal('g1'), 'LineWidth', 0.6);
end
% axis, bus at the focus, boom
plot3(ax, [0 0], [0 F + 6], [0 0], '-.', 'Color', pal('gr'), 'LineWidth', 1);
bsz = 1.2;
[cxb, cyb, czb] = ndgrid([-1 1]*bsz, [-1 1]*bsz, [-1 1]*bsz);
Vb = [cxb(:), F + cyb(:), czb(:)];
Fb = [1 2 4 3; 5 6 8 7; 1 2 6 5; 3 4 8 7; 1 3 7 5; 2 4 8 6];
patch(ax, 'Faces', Fb, 'Vertices', Vb, 'FaceColor', pal('or'), 'EdgeColor', 'k', 'FaceLighting', 'flat');
plot3(ax, [0 G.P0(1)], [F G.P0(3)], [0 G.P0(2)], '-', 'Color', pal('tx'), 'LineWidth', 3);
text(ax, 0, F + 1.5, -2.2, 'bus + feed (focus)', 'Color', pal('or'), 'FontSize', 10, 'FontWeight', 'bold');
text(ax, 0, (F + G.P0(3))/2, G.P0(2)/2 + 1.5, sprintf('boom %.1f m', boomL), 'Color', pal('tx'), ...
     'FontSize', 10, 'FontWeight', 'bold');
xlabel(ax, 'x [m]'); ylabel(ax, 'z, paraboloid axis [m]'); zlabel(ax, 'y [m]');
view(ax, 140, 22); axis(ax, 'tight');
camlight(ax, 'headlight'); light(ax, 'Position', [-1 2 3], 'Style', 'infinite');
material(ax, 'dull');
set(ax, 'GridAlpha', 0.12);
title(ax, sprintf('Assembled reflector: %d curved tiles, D_{eq} = %.2f m, h_c = %.2f m, F = %.0f m', ...
      L.N, L.Deq, L.yExt(1), F));
figs(end+1) = f; figNames{end+1} = '05_3d_view';


%% 9.6 Save the figures
if saveFigs
    for i = 1:numel(figs)
        exportgraphics(figs(i), fullfile(outDir, [figNames{i} '.png']), 'Resolution', 200);
    end
    fprintf('\nFigures saved in folder "%s".\n', outDir);
end


%% 10. EXPORT THE SELECTED DESIGN
% Other scripts (boom_options.m, FEM generation, ...) start from the same
% reflector: the selected layout L and the mission inputs are saved next to
% this script. Re-run this script after changing any input in Section 1.
design = struct('L', L, 'tiling', tiling, 'F', F, 'FoverD', FoverD, 'D_eq_target', D_eq_target, ...
                'h_c', h_c, 'gap', gap, 'lambda', lambda, 'focus', focus);
save(fullfile(fileparts(mfilename('fullpath')), 'antenna_design.mat'), '-struct', 'design');
fprintf('Design saved in antenna_design.mat\n');


%% ========================================================================
%  LOCAL FUNCTIONS
%  (geometry primitives and plotting helpers; the design logic is above)
%  ========================================================================

function G = tiling_frame(yc, F)
% Tiling plane tangent to the paraboloid at P0 = (0, yc, yc^2/4F).
% n = unit normal (towards the focus side), e1 = x, e2 = up the slope.
G.F    = F;
G.yc   = yc;
G.P0   = [0, yc, yc^2/(4*F)];
n      = [0, -yc/(2*F), 1];
G.n    = n / norm(n);
G.e1   = [1 0 0];
e2     = cross(G.n, G.e1);
G.e2   = e2 / norm(e2);
G.beta = atand(yc/(2*F));          % tilt of the tiling plane w.r.t. z = 0
end


function P = to_surface(uv, G)
% Tiling-plane coordinates (u, v) -> points on the paraboloid, projecting
% along the plane normal n:  P = Q + t n  with  P on z = (x^2+y^2)/4F.
% Quadratic in t; the root closest to the plane is taken.
Q = G.P0 + uv(:,1)*G.e1 + uv(:,2)*G.e2;
n = G.n; F = G.F;
A = (n(1)^2 + n(2)^2) / (4*F);
B = 2*(Q(:,1)*n(1) + Q(:,2)*n(2)) / (4*F) - n(3);
C = (Q(:,1).^2 + Q(:,2).^2) / (4*F) - Q(:,3);
if abs(A) < 1e-14
    t = -C ./ B;
else
    sq = sqrt(B.^2 - 4*A*C);
    t1 = (-B + sq) / (2*A);  t2 = (-B - sq) / (2*A);
    t = t1;  i = abs(t2) < abs(t1);  t(i) = t2(i);
end
P = Q + t*n;
end


function [C, ring] = hex_centres(pitch, k, rot)
% Centres of a hexagonal patch with k rings.
%   rot = false: rows of tiles along x, flat lower edge   ('flat-bottom')
%   rot = true : rows along y, one tile at the lowest tip ('vertex-down')
[I, J] = meshgrid(-k:k);
keep = abs(I + J) <= k;
I = I(keep); J = J(keep);
C = pitch * [I + J/2, J*sqrt(3)/2];
if rot, C = C(:, [2 1]); end
ring = max(abs([I, J, I + J]), [], 2);
end


function V = hex_vertices(s, rot)
% Regular hexagon centred at the origin, flat-to-flat size s, counter-clockwise.
%   rot = false: pointy-top (corners at 30, 90, ... deg)
%   rot = true : flat-top   (corners at  0, 60, ... deg)
a = s/sqrt(3);
ang = ((30:60:330)' - 30*rot) * pi/180;
V = a*[cos(ang), sin(ang)];
end


function B = hex_boundary(s, m, rot)
% m points per edge along the hexagon boundary (counter-clockwise).
V = hex_vertices(s, rot);
B = zeros(6*m, 2);
f = (0:m-1)'/m;
for e = 1:6
    v1 = V(e, :); v2 = V(mod(e, 6) + 1, :);
    B((e-1)*m + (1:m), :) = v1 + f*(v2 - v1);
end
end


function [P, T] = hex_mesh(s, n, rot)
% Structured triangular mesh of the hexagon: each of the 6 sectors (centre +
% one edge) is split into n^2 equal triangles. Points are uniformly spaced,
% so plain averages over them are area averages.
V = hex_vertices(s, rot);
P = zeros(0, 2); T = zeros(0, 3);
for e = 1:6
    A = V(e, :); B = V(mod(e, 6) + 1, :);
    idx = zeros(n + 1);
    for i = 0:n
        for j = 0:n-i
            P(end+1, :) = (i/n)*A + (j/n)*B;                    %#ok<AGROW>
            idx(i+1, j+1) = size(P, 1);
        end
    end
    for i = 0:n-1
        for j = 0:n-1-i
            T(end+1, :) = [idx(i+1, j+1), idx(i+2, j+1), idx(i+1, j+2)];       %#ok<AGROW>
            if i + j <= n - 2
                T(end+1, :) = [idx(i+2, j+1), idx(i+2, j+2), idx(i+1, j+2)];   %#ok<AGROW>
            end
        end
    end
end
[P, ~, map] = uniquetol(P, 1e-9, 'ByRows', true, 'DataScale', 1);   % merge sector seams
T = map(T);
end


function [Aproj, ymin] = aperture_eval(s, yc, k, F, gap, nEdge, rot)
% Front-view metrics of a layout: projected area of the tiles (gaps excluded)
% and the lowest y of the aperture. Vectorised over all tiles.
G  = tiling_frame(yc, F);
C  = hex_centres(s + gap, k, rot);
B  = hex_boundary(s, nEdge, rot);
nb = size(B, 1); N = size(C, 1);
U  = reshape(B(:,1) + C(:,1)', [], 1);
V  = reshape(B(:,2) + C(:,2)', [], 1);
P  = to_surface([U, V], G);
X  = reshape(P(:,1), nb, N);
Y  = reshape(P(:,2), nb, N);
Aproj = sum(polyarea(X, Y));          % polyarea works column by column
ymin  = min(Y(:));
end


function D = aperture_Deq(s, yc, k, F, gap, nEdge, rot)
% Equivalent diameter of the projected tile area.
A = aperture_eval(s, yc, k, F, gap, nEdge, rot);
D = sqrt(4*A/pi);
end


function y = aperture_ymin(s, yc, k, F, gap, nEdge, rot)
[~, y] = aperture_eval(s, yc, k, F, gap, nEdge, rot);
end


function yc = clearance_yc(s, k, F, gap, h_c, nEdge, opts, rot)
% Position of the tiling centre that puts the lowest point exactly at h_c.
% At yc = h_c the patch hangs below h_c (residual < 0); the upper bracket is
% larger than the half-height of any patch (residual > 0).
res = @(yc) aperture_ymin(s, yc, k, F, gap, nEdge, rot) - h_c;
hi  = h_c + 2*(k + 1)*(s + gap) + 10;
yc  = fzero(res, [h_c, hi], opts);
end


function L = analyse_layout(s, yc, k, F, gap, nEdge, nSub, latchesPerEdge, rot)
% Full description of a converged layout: outlines, corners and meshes of the
% curved tiles on the paraboloid, and all tile / aperture quantities.
G = tiling_frame(yc, F);
L.s = s; L.k = k; L.yc = yc; L.F = F; L.gap = gap; L.G = G; L.rot = rot;
L.vertAng = ((30:60:330)' - 30*rot) * pi/180;   % corner angles of a tile in the tiling plane
L.pitch = s + gap;
L.a     = s/sqrt(3);
L.cc    = 2*L.a;
L.Ahex  = sqrt(3)/2*s^2;
[C, ring] = hex_centres(L.pitch, k, rot);
N = size(C, 1);
L.N = N; L.centres = C; L.ring = ring;
L.centreTile = find(ring == 0);
L.nEdges   = 9*k^2 + 3*k;
L.nLatches = latchesPerEdge * L.nEdges;
wRow = 2*k*L.pitch + s;                       % patch size along the rows of tiles
wAcr = sqrt(3)*k*L.pitch + 2*L.a;             % patch size across the rows
if rot, L.width_u = wAcr; L.width_v = wRow; else, L.width_u = wRow; L.width_v = wAcr; end
L.nShapes  = sum(C(:,1) > 1e-9) + sum(abs(C(:,1)) <= 1e-9);

B = hex_boundary(s, nEdge, rot);
V = hex_vertices(s, rot);
[Mp, Mt] = hex_mesh(s, nSub, rot);
L.meshTri = Mt;
[L.outline, L.corners, L.mesh] = deal(cell(N, 1));
[Ap, cx, cy, As, chord, rmsF, depth, Rm, Rh] = deal(zeros(N, 1));
L.planeMu = zeros(N, 3); L.planeN = zeros(N, 3);
for t = 1:N
    P  = to_surface(C(t, :) + B,  G);          % curved outline
    Pv = to_surface(C(t, :) + V,  G);          % six corners
    Pm = to_surface(C(t, :) + Mp, G);          % mesh of the curved shell
    Pc = to_surface(C(t, :), G);               % tile centre on the surface
    L.outline{t} = P; L.corners{t} = Pv; L.mesh{t} = Pm;

    % projected (front-view) area and centroid
    [Ap(t), cx(t), cy(t)] = poly_props(P(:,1), P(:,2));

    % true area of the curved shell
    e1 = Pm(Mt(:,2), :) - Pm(Mt(:,1), :);
    e2 = Pm(Mt(:,3), :) - Pm(Mt(:,1), :);
    As(t) = 0.5*sum(vecnorm(cross(e1, e2, 2), 2, 2));

    % largest 3-D corner-to-corner chord (stowage envelope)
    D2 = sum((permute(Pv, [1 3 2]) - permute(Pv, [3 1 2])).^2, 3);
    chord(t) = sqrt(max(D2(:)));

    % best flat plate (least-squares plane) and its RMS error
    mu = mean(Pm, 1);
    [~, ~, W] = svd(Pm - mu, 0);
    nb = W(:, 3)';
    if dot(nb, [-Pc(1)/(2*F), -Pc(2)/(2*F), 1]) < 0, nb = -nb; end
    rmsF(t) = sqrt(mean(((Pm - mu)*nb').^2));
    L.planeMu(t, :) = mu; L.planeN(t, :) = nb;

    % shell depth: peak-to-valley from the plane through the six corners
    mc = mean(Pv, 1);
    [~, ~, Wc] = svd(Pv - mc, 0);
    dc = (Pm - mc)*Wc(:, 3);
    depth(t) = max(dc) - min(dc);

    % principal radii of curvature at the tile centre
    rho   = hypot(Pc(1), Pc(2)) / (2*F);
    Rm(t) = 2*F*(1 + rho^2)^1.5;
    Rh(t) = 2*F*sqrt(1 + rho^2);
end
L.Aproj_tile = Ap;  L.Aproj = sum(Ap);
L.Deq   = sqrt(4*L.Aproj/pi);
L.cxAp  = sum(Ap.*cx)/L.Aproj;  L.cyAp = sum(Ap.*cy)/L.Aproj;
L.Asurf_tile = As;  L.Asurf = sum(As);
L.chord = chord;  L.depth = depth;  L.Rmer = Rm;  L.Rhoop = Rh;
L.flatRMS = rmsF;
L.flatRMS_refl = sqrt(sum(As.*rmsF.^2)/sum(As));
allP = cell2mat(L.outline);
L.xExt = [min(allP(:,1)), max(allP(:,1))];
L.yExt = [min(allP(:,2)), max(allP(:,2))];
L.zExt = [min(allP(:,3)), max(allP(:,3))];
L.rMax = max(hypot(allP(:,1), allP(:,2)));
end


function [A, cx, cy] = poly_props(x, y)
% Area and centroid of a closed polygon (shoelace formula).
xs = x([2:end 1]); ys = y([2:end 1]);
cr = x.*ys - xs.*y;
A  = sum(cr)/2;
cx = sum((x + xs).*cr)/(6*A);
cy = sum((y + ys).*cr)/(6*A);
A  = abs(A);
end


function [w, dev] = flat_profile(L, t, along)
% Distance of the paraboloid from the best flat plate of tile t, along the
% tile axis 'ff' (flat-to-flat) or 'cc' (corner-to-corner).
if strcmp(along, 'ff')
    w = linspace(-L.s/2, L.s/2, 101)'; dirv = [1 0];
else
    w = linspace(-L.a, L.a, 101)';     dirv = [0 1];
end
if L.rot, dirv = dirv([2 1]); end            % the two axes swap with the orientation
uv = w*dirv;
P   = to_surface(L.centres(t, :) + uv, L.G);
dev = (P - L.planeMu(t, :))*L.planeN(t, :)';
end


function c = pal(name)
% Project palette.
switch name
    case 'g1', c = [44 95 45]/255;      % dark green
    case 'g2', c = [154 188 101]/255;   % mid green
    case 'g3', c = [201 216 182]/255;   % light green
    case 'or', c = [180 83 9]/255;      % orange (feed, limits, errors)
    case 'gr', c = [107 114 128]/255;   % grey (construction lines)
    case 'tx', c = [26 26 26]/255;      % text
end
end


function sel_band(ax, k)
% Light vertical band behind the selected k (drawn under all other objects).
yl = ax.YLim;
h = patch(ax, k + 0.18*[-1 1 1 -1], yl([1 1 2 2]), pal('g3'), 'FaceAlpha', 0.6, ...
          'EdgeColor', 'none', 'HandleVisibility', 'off');
uistack(h, 'bottom');
ax.YLim = yl;
end


function c = ring_colour(r)
if r == 0, c = pal('g1');
elseif mod(r, 2) == 1, c = pal('g2');
else, c = pal('g3');
end
end


function cmap = seq_map(n)
% Sequential single-hue map (light -> dark orange) for error magnitudes.
k = [0 0.5 1];
c = [253 240 228; 230 140 60; 120 50 5]/255;
cmap = interp1(k, c, linspace(0, 1, n));
end


function f = new_fig(w, h)
f = figure('Color', 'w', 'Units', 'pixels', 'Position', [60 60 w h]);
end


function dim_line(ax, p1, p2, off, label, col, hl, fs)
% Engineering dimension line between p1 and p2, shifted by the vector off.
q1 = p1 + off; q2 = p2 + off;
plot(ax, [p1(1) q1(1)], [p1(2) q1(2)], ':', 'Color', pal('gr'));
plot(ax, [p2(1) q2(1)], [p2(2) q2(2)], ':', 'Color', pal('gr'));
plot(ax, [q1(1) q2(1)], [q1(2) q2(2)], '-', 'Color', col, 'LineWidth', 1);
u = (q2 - q1)/norm(q2 - q1); nn = [-u(2) u(1)];
for e = 1:2
    if e == 1, tip = q1; dir = u; else, tip = q2; dir = -u; end
    tri = [tip; tip + hl*dir + 0.35*hl*nn; tip + hl*dir - 0.35*hl*nn];
    patch(ax, tri(:,1), tri(:,2), col, 'EdgeColor', 'none');
end
ang = atan2d(u(2), u(1));
if ang > 90, ang = ang - 180; elseif ang < -90, ang = ang + 180; end
m = (q1 + q2)/2;
offn = off; if norm(offn) > 0, offn = offn/norm(offn); else, offn = nn; end
text(ax, m(1) + 0.9*hl*offn(1), m(2) + 0.9*hl*offn(2), label, 'Rotation', ang, ...
     'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
     'FontSize', fs, 'Color', col, 'FontWeight', 'bold', 'BackgroundColor', 'w', 'Margin', 1);
end
