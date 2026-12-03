%% BOOM_OPTIONS - support concepts that keep the RF path of the offset reflector clear
%
% PURPOSE
%   antenna_tiling.m joins the bus (at the focus) to the centre of the
%   reflector with a straight boom. That boom lies along the CENTRAL RAY, so
%   it shadows both the wave travelling from the feed to the reflector and
%   the collimated beam reflected towards the Earth (blockage). This script
%   builds several alternative support concepts on the SAME reflector,
%   computes their blockage and draws them side by side.
%
% RF KEEP-OUT VOLUME (what must stay empty)
%   1. Feed cone      : all segments from the focus to the reflector surface.
%   2. Reflected beam : the prism whose cross-section is the aperture, parallel
%                       to the axis (+z), from the surface towards the Earth.
%   An offset reflector leaves three free regions for structure:
%     (i)   behind the reflector (non-reflecting side of the tiles);
%     (ii)  the corridor below the lower edge, i.e. the clearance h_c;
%     (iii) the space outside the aperture footprint (beyond the side edges).
%   A STRAIGHT member leaving the focus is clear only if (a) its extension
%   misses the reflector and (b) its front-view projection does not cross the
%   aperture. On an offset dish (b) holds only for anchors on the LOWER rim:
%   the aperture hides everything above and beside it (Figure 1b).
%
% CONCEPTS
%   REF  central boom to the reflector centre (current)       reference
%   A1   edge boom to the lower rim + back frame              user idea A
%   A2   lateral dog-leg boom to the side rim + back frame    user idea A
%   B    keel through the clearance + back-up truss           user idea B
%   C1   symmetric tripod to the rim (top + sides)            user idea C
%   C2   tripod anchored on the lower rim only                user idea C, offset version
%   D    bus behind the reflector, light feed boom            additional idea
%
% BLOCKAGE MODEL
%   Members are cylinders of diameter d. The aperture is sampled on a regular
%   grid (step dGrid). A sample is blocked
%     - on the feed side, if the ray focus -> surface point passes within d/2
%       of a member (the first R_feed metres, the feed itself, are skipped);
%     - on the beam side, if a member seen along the axis covers the sample
%       and lies in front of the surface.
%   Uniform illumination is assumed (no edge taper): conservative near the
%   rim. Gain loss for a blocked area fraction eta: ~ 20 log10(1 - eta).
%
% INPUT
%   antenna_design.mat, written by antenna_tiling.m (run automatically if
%   missing). Re-run antenna_tiling.m after changing the reflector.
%
% REQUIREMENTS: MATLAB R2020a or later, no toolbox.

thisDir = fileparts(mfilename('fullpath'));
if ~isfile(fullfile(thisDir, 'antenna_design.mat'))
    run(fullfile(thisDir, 'antenna_tiling.m'));
    endf
clear; close all; clc;
thisDir = fileparts(mfilename('fullpath'));


%% 1. INPUTS
% --- members
d_boom    = 0.40;     % diameter of a single long boom [m]
d_leg     = 0.25;     % diameter of tripod legs and keel [m]
d_truss   = 0.15;     % diameter of back-frame / back-up truss members [m]
% --- bus and feed
busHalf   = 1.20;     % half side of the bus box [m]
R_feed    = 0.50;     % feed horn size: rays are not checked closer than this to the focus [m]
% --- anchors on the reflector
rimDrop   = 1.00;     % anchor brackets reach this far outside the rim, in the aperture plane [m]
backOff   = 0.50;     % anchors and back frame sit this far behind the surface [m]
h_truss   = 1.50;     % depth of the back-up truss (concept B) [m]
% --- numerics and output
dGrid     = 0.05;     % aperture sampling step for blockage [m]
saveFigs  = true;
outDir    = fullfile(thisDir, 'figures');


%% 2. REFLECTOR AND RF VOLUMES
% The reflector comes from antenna_tiling.m. Its rim (outer boundary of the
% tiled area) is built in the tiling plane as the union of the hexagons
% (gaps closed), densified and projected on the paraboloid. The rim defines
% both RF volumes: feed cone = focus + rim, reflected beam = rim extruded
% along +z.

D  = load(fullfile(thisDir, 'antenna_design.mat'));
L  = D.L;  G = L.G;  F = D.F;  h_c = D.h_c;
focus = [0 0 F];
P0    = G.P0;                                   % centre of the central tile
zsurf = @(x, y) (x.^2 + y.^2)/(4*F);            % parent paraboloid

% rim of the tiled area
Vh = L.pitch*(1 + 1e-6)/sqrt(3)*[cos(L.vertAng), sin(L.vertAng)];   % tile corners (orientation from the design)
ps = repmat(polyshape(), L.N, 1);
for t = 1:L.N
    ps(t) = polyshape(L.centres(t,1) + Vh(:,1), L.centres(t,2) + Vh(:,2));
end
[bu, bv] = boundary(union(ps));
bu = bu(1:end-1); bv = bv(1:end-1);            % open loop
rim3  = to_surface(densify([bu bv], 8), G);     % rim on the paraboloid (x, y, z)
nRim  = size(rim3, 1);
apPoly = polyshape(rim3(:,1), rim3(:,2), 'Simplify', false);   % aperture footprint (front view)
cAp   = [L.cxAp, L.cyAp];                       % aperture centroid
zTop  = F + 4;                                  % where the drawn beam stops

% sampling grid of the aperture
[Xg, Yg] = meshgrid(L.xExt(1):dGrid:L.xExt(2), L.yExt(1):dGrid:L.yExt(2));
inAp  = reshape(isinterior(apPoly, Xg(:), Yg(:)), size(Xg));
Pg    = [Xg(inAp), Yg(inAp)];
Zg    = zsurf(Pg(:,1), Pg(:,2));
Psurf = [Pg, Zg];
nP    = size(Psurf, 1);
% feed rays: from R_feed off the focus up to the surface point
rayLen = vecnorm(Psurf - focus, 2, 2);
rayP1  = focus + R_feed*(Psurf - focus)./rayLen;
rayD   = Psurf - rayP1;
rayA   = sum(rayD.^2, 2);

fprintf('==================== 2. REFLECTOR ====================\n');
fprintf('Tiles %d, F = %.2f m, h_c = %.2f m, aperture area (gaps closed) %.1f m^2\n', ...
        L.N, F, h_c, area(apPoly));
fprintf('Blockage grid: %d samples, step %.0f mm\n', nP, 1e3*dGrid);


%% 3. BUS FRAME AND ANCHOR POINTS
% Bus: a box whose FRONT face contains the feed at the focus and faces the
% reflector centre (axis u0). Its front face is perpendicular to u0, so the
% box itself is outside the feed cone. Members leave the bus from points on
% its faces chosen away from the RF volumes:
%   frontLow  : lower edge of the front face (towards the clearance corridor)
%   frontHigh : upper edge of the front face
%   sideL/R   : centres of the side faces (+-x)
%   backLow   : lower edge of the back face
% Anchors on the reflector: a rim point S is moved rimDrop outwards (in the
% aperture plane, away from the centroid) and backOff behind the surface.

u0 = (P0 - focus)/norm(P0 - focus);             % feed boresight (to the dish centre)
ex = [1 0 0];
w  = cross(ex, u0);                             % "up" in the bus frame
busC = focus - busHalf*u0;                      % bus centre (feed on the front face)
bus.frontLow  = focus - busHalf*w;
bus.frontHigh = focus + busHalf*w;
bus.sideL     = busC - busHalf*ex;
bus.sideR     = busC + busHalf*ex;
bus.backLow   = focus - 2*busHalf*u0 - busHalf*w;
busCorners = busC + busHalf*[-1 -1 -1; 1 -1 -1; -1 1 -1; 1 1 -1; ...
                             -1 -1 1; 1 -1 1; -1 1 1; 1 1 1]*[ex; u0; w];
fprintf('\nBus envelope y = %.2f ... %.2f m (must stay below h_c = %.2f m)\n', ...
        min(busCorners(:,2)), max(busCorners(:,2)), h_c);

% characteristic rim points
near0  = abs(rim3(:,1)) < L.s/2;
[~, i] = min(rim3(:,2) + 1e3*~near0);          S.low0 = rim3(i,:);   % lower rim, x = 0
[~, i] = max(rim3(:,2) - 1e3*~near0);          S.top  = rim3(i,:);   % upper rim, x = 0
[~, i] = min(rim3(:,2) + 1e3*(rim3(:,1) > 0)); S.lowL = rim3(i,:);   % lower-left corner
S.lowR = S.lowL .* [-1 1 1];                                          % mirror
[~, i] = min(rim3(:,1) + 1e-3*abs(rim3(:,2) - L.yc)); S.left = rim3(i,:);
S.right = S.left .* [-1 1 1];

anchor = @(Sp, drop, back) Sp + drop*[(Sp(1:2) - cAp)/norm(Sp(1:2) - cAp), 0] ...
                              - back*surf_normal(Sp, F);
A.low0  = anchor(S.low0,  rimDrop, backOff);
A.low0d = anchor(S.low0,  rimDrop, 2.5);       % deep bracket (depth for the tripod)
A.lowL  = anchor(S.lowL,  rimDrop, backOff);
A.lowR  = anchor(S.lowR,  rimDrop, backOff);
A.left  = anchor(S.left,  rimDrop, backOff);
A.right = anchor(S.right, rimDrop, backOff);
A.top   = anchor(S.top,   rimDrop, backOff);

% back frame: a spine (x = 0) and a cross beam (y = y_c) behind the tiles
nb    = 14;
ySp   = linspace(S.low0(2) + 0.3, S.top(2) - 0.3, nb)';
spine = to_back([zeros(nb,1), ySp], F, backOff);
xCr   = linspace(S.left(1) + 0.3, S.right(1) - 0.3, nb)';
cross_ = to_back([xCr, L.yc*ones(nb,1)], F, backOff);
frame = [poly_segs(spine, d_truss, 2); poly_segs(cross_, d_truss, 2)];

% back-up truss (concept B): front nodes on the back of every tile, back
% nodes h_truss deeper, back chord between neighbouring tiles, verticals
Sc  = to_surface(L.centres, G);
Nc  = surf_normal(Sc, F);
Fn  = Sc - 0.15*Nc;                             % front nodes (tile back faces)
Bn  = Sc - (0.15 + h_truss)*Nc;                 % back nodes
Dc  = sqrt((L.centres(:,1) - L.centres(:,1)').^2 + (L.centres(:,2) - L.centres(:,2)').^2);
[ii, jj] = find(triu(abs(Dc - L.pitch) < 1e-6*L.pitch));
truss = [Bn(ii,:), Bn(jj,:), d_truss*ones(numel(ii),1), 2*ones(numel(ii),1); ...
         Fn, Bn, d_truss*ones(L.N,1), 2*ones(L.N,1)];
iHub  = L.centreTile;
rowB  = find(L.centres(:,2) == min(L.centres(:,2)));     % bottom row of tiles
[~, k1] = min(L.centres(rowB,1)); [~, k2] = max(L.centres(rowB,1));
iBotL = rowB(k1); iBotR = rowB(k2);


%% 4. THE CONCEPTS
% Each concept is a list of members [A(1:3) B(1:3) d role], role 1 = main
% load path (boom, legs), role 2 = back structure. Members are straight.

C = struct('tag', {}, 'name', {}, 'note', {}, 'seg', {}, 'busAt', {});

% REF - central boom (antenna_tiling.m)
C(end+1) = mk('REF', 'Central boom (current)', ...
    'along the central ray: shadows feed cone and beam', ...
    seg(focus + 0.6*w, P0, d_boom, 1), 'focus');

% A1 - edge boom to the lower rim, reflector carried by a back frame
C(end+1) = mk('A1', 'Edge boom to the lower rim', ...
    'boom runs in the clearance corridor; spine + cross behind the tiles', ...
    [seg(bus.frontLow, A.low0, d_boom, 1); seg(A.low0, spine(1,:), d_truss, 2); frame], 'focus');

% A2 - lateral dog-leg boom: sideways below the aperture, then up outside it
K1 = [L.xExt(1) - 2.0, -0.5, 0.5*F];
C(end+1) = mk('A2', 'Lateral dog-leg boom', ...
    'first leg below the aperture, second outside its side edge', ...
    [seg(bus.sideL, K1, d_boom, 1); seg(K1, A.left, d_boom, 1); ...
     seg(A.left, cross_(1,:), d_truss, 2); frame], 'focus');

% B - keel through the clearance + back-up truss behind the whole reflector
Kb = [0, 0.0, -3.0];
C(end+1) = mk('B', 'Keel + back-up truss', ...
    'keel below the axis to the back; truss carries every tile from behind', ...
    [seg(bus.backLow, Kb, d_leg, 1); seg(Kb, Bn(iHub,:), d_leg, 1); ...
     seg(Kb, Bn(iBotL,:), d_leg, 1); seg(Kb, Bn(iBotR,:), d_leg, 1); truss], 'focus');

% C1 - symmetric tripod to the rim (what works on a centre-fed dish)
C(end+1) = mk('C1', 'Rim tripod (top + sides)', ...
    'legs cross the reflected beam: not compatible with an offset dish', ...
    [seg(bus.frontHigh, A.top, d_leg, 1); seg(bus.sideL, A.left, d_leg, 1); ...
     seg(bus.sideR, A.right, d_leg, 1); frame], 'focus');

% C2 - tripod anchored on the lower rim only (offset-compatible)
C(end+1) = mk('C2', 'Lower-rim tripod', ...
    'three legs in the clearance corridor, spread in x and in depth', ...
    [seg(bus.frontLow - busHalf*ex, A.lowL, d_leg, 1); seg(bus.frontLow + busHalf*ex, A.lowR, d_leg, 1); ...
     seg(bus.backLow, A.low0d, d_leg, 1); ...
     poly_segs([A.lowL; A.low0d; A.lowR], d_truss, 2); seg(A.low0d, spine(1,:), d_truss, 2); ...
     seg(A.lowL, A.low0, d_truss, 2); seg(A.low0, A.lowR, d_truss, 2); frame], 'focus');

% D - bus behind the reflector, only the light feed on a boom
busD   = [0, -0.5, -3.0];                       % bus centre, behind the vertex region
feedBk = focus - 0.6*u0;                        % back of the feed horn
C(end+1) = mk('D', 'Bus behind the dish, feed boom', ...
    'heavy bus fixed to the back frame; light boom carries only the feed', ...
    [seg(busD + [0 0 busHalf], feedBk, d_leg, 1); ...
     seg(busD + [0 busHalf 0], Bn(iHub,:), d_leg, 1); seg(busD + [0 busHalf 0], Bn(iBotL,:), d_leg, 1); ...
     seg(busD + [0 busHalf 0], Bn(iBotR,:), d_leg, 1); frame], 'back');

nC = numel(C);


%% 5. BLOCKAGE OF EVERY CONCEPT
% Members entirely behind the paraboloid cannot touch either RF volume and
% are skipped; all the others are tested against every aperture sample.
% For the main members the script also measures the MARGIN: the smallest
% gap between the member surface and the RF volumes. Zero blockage with a
% 5 cm margin is not the same design as zero blockage with a 1 m margin
% (pointing errors, thermal bending, feed spill-over beyond the rim).

fprintf('\n==================== 5. BLOCKAGE ====================\n');
fprintf('%-4s %-32s %8s %8s %8s %8s %8s %9s %10s  %s\n', 'tag', 'concept', 'main[m]', 'back[m]', ...
        'feed[%]', 'beam[%]', 'tot[%]', 'loss[dB]', 'margin[m]', 'blocking members');
for ic = 1:nC
    Sg = C(ic).seg;
    mIn = false(nP, 1); mOut = false(nP, 1); hitSeg = false(size(Sg, 1), 1);
    for m = 1:size(Sg, 1)
        Pa = Sg(m, 1:3); Pb = Sg(m, 4:6); r = Sg(m, 7)/2;
        if fully_behind(Pa, Pb, r, F), continue; end
        hIn  = feed_shadow(rayP1, rayD, rayA, Pa, Pb, r);
        hOut = beam_shadow(Pg, Zg, Pa, Pb, r);
        hitSeg(m) = any(hIn | hOut);
        mIn = mIn | hIn;  mOut = mOut | hOut;
    end
    % clearance: smallest gap between a main member surface and the RF volumes
    gap = inf;
    for m = find(Sg(:,8) == 1)'
        Pa = Sg(m, 1:3); Pb = Sg(m, 4:6); r = Sg(m, 7)/2;
        if fully_behind(Pa, Pb, r, F), continue; end
        gap = min(gap, rf_gap(rayP1, rayD, rayA, Pg, Zg, Pa, Pb, r));
    end
    C(ic).gap = gap;
    lenM = vecnorm(Sg(:,4:6) - Sg(:,1:3), 2, 2);
    C(ic).mIn = mIn; C(ic).mOut = mOut; C(ic).hitSeg = hitSeg;
    C(ic).etaIn  = mean(mIn);
    C(ic).etaOut = mean(mOut);
    C(ic).eta    = mean(mIn | mOut);
    C(ic).lossdB = abs(20*log10(1 - C(ic).eta));
    C(ic).lenMain = sum(lenM(Sg(:,8) == 1));
    C(ic).lenBack = sum(lenM(Sg(:,8) == 2));
    fprintf('%-4s %-32s %8.1f %8.1f %8.2f %8.2f %8.2f %9.3f %10.2f  %d\n', C(ic).tag, C(ic).name, ...
        C(ic).lenMain, C(ic).lenBack, 100*C(ic).etaIn, 100*C(ic).etaOut, 100*C(ic).eta, ...
        C(ic).lossdB, C(ic).gap, nnz(hitSeg));
end
fprintf(['margin = smallest gap between the surface of a main member and the RF volumes\n' ...
         '         (negative = the member is inside them).\n' ...
         'Note: back structures (role 2) are drawn simplified; their length is only an\n' ...
         '      order of magnitude. Blockage assumes uniform illumination.\n']);


%% 6. FIGURES
if saveFigs && ~exist(outDir, 'dir'), mkdir(outDir); end
figs = gobjects(0); figNames = {};

% reflector mesh for the 3-D views (one patch for all tiles)
nv = size(L.mesh{1}, 1); nt = size(L.meshTri, 1);
Vall = zeros(L.N*nv, 3); Fall = zeros(L.N*nt, 3);
for t = 1:L.N
    Vall((t-1)*nv + (1:nv), :) = L.mesh{t};
    Fall((t-1)*nt + (1:nt), :) = L.meshTri + (t-1)*nv;
end
scene.V = Vall; scene.F = Fall; scene.rim = rim3; scene.focus = focus; scene.zTop = zTop;
scene.busC = busC; scene.busAx = busHalf*[ex; u0; w];
scene.busD = busD; scene.busHalf = busHalf;


%% 6.1 Figure 1 - where structure may go: RF keep-out volume
f = new_fig(1500, 760);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, 'RF keep-out volume of the offset reflector and the free regions for structure', ...
      'FontWeight', 'bold');

% (a) side view, plane x = 0
ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); box(ax, 'off');
yl0 = S.low0(2); yh0 = S.top(2);
ySurf = linspace(yl0, yh0, 200)'; zSurf = zsurf(0, ySurf);
yMin = -7; yMax = yh0 + 5; zMin = -7; zMax = F + 9;
yy = linspace(yMin, yMax, 300)'; zz = zsurf(0, yy);
% free regions
fill(ax, [zz; zMin; zMin], [yy; yMax; yMin], pal('g3'), 'FaceAlpha', 0.45, 'EdgeColor', 'none');
yb = linspace(yMin, yl0, 100)';
fill(ax, [zsurf(0, yb); F; F; zMax; zMax], [yb; 0; yl0; yl0; yMin], pal('g3'), ...
     'FaceAlpha', 0.45, 'EdgeColor', 'none');
% RF volumes
fill(ax, [F; zSurf], [0; ySurf], pal('rf'), 'FaceAlpha', 0.25, 'EdgeColor', pal('rf'));
fill(ax, [zSurf; zMax; zMax], [ySurf; yh0; yl0], pal('rf'), 'FaceAlpha', 0.12, 'EdgeColor', 'none');
plot(ax, zz, yy, '--', 'Color', pal('gr'), 'LineWidth', 1);
plot(ax, zSurf, ySurf, '-', 'Color', pal('g1'), 'LineWidth', 4);
plot(ax, [zMin, zMax], [0 0], ':', 'Color', pal('gr'));
draw_box2d(ax, scene, pal('or'));
plot(ax, [focus(3), P0(3)], [0, P0(2)], '-', 'Color', pal('bad'), 'LineWidth', 3);
text(ax, (F + P0(3))/2 + 0.8, P0(2)/2 + 0.8, 'central boom = central ray', 'Color', pal('bad'), ...
     'FontSize', 10, 'FontWeight', 'bold', 'Rotation', -42);
text(ax, 9.5, 22.5, {'feed cone'}, 'Color', pal('rf'), 'FontSize', 11, 'FontWeight', 'bold');
text(ax, zMax - 0.5, (yl0 + yh0)/2 + 4, {'reflected beam', '\rightarrow Earth'}, 'Color', pal('rf'), ...
     'FontSize', 11, 'FontWeight', 'bold', 'HorizontalAlignment', 'right');
text(ax, zMin + 0.5, yMax - 2, {'(i) free:', 'behind the reflector'}, 'Color', pal('g1'), ...
     'FontSize', 10, 'FontWeight', 'bold', 'VerticalAlignment', 'top');
text(ax, F + 1, -3.5, {'(ii) free: clearance corridor', sprintf('below the lower edge (h_c = %.1f m)', h_c)}, ...
     'Color', pal('g1'), 'FontSize', 10, 'FontWeight', 'bold');
text(ax, F - 0.5, yh0 + 2.5, {'free but unreachable in this plane', '(the beam is in between)'}, ...
     'Color', pal('gr'), 'FontSize', 9, 'HorizontalAlignment', 'center');
xlabel(ax, 'z, along the paraboloid axis [m]'); ylabel(ax, 'y [m]');
xlim(ax, [zMin zMax]); ylim(ax, [yMin yMax]);
title(ax, '(a) Side view (x = 0): blue = must stay empty, green = free');

% (b) front view: which anchors a straight leg from the focus may reach
ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); box(ax, 'off');
ang = atan2(rim3(:,2), rim3(:,1));
[aMin, iMin] = min(ang); [aMax, iMax] = max(ang);
arc1 = cyc(iMin, iMax, nRim); arc2 = fliplr(cyc(iMax, iMin, nRim));
if mean(vecnorm(rim3(arc1,1:2), 2, 2)) < mean(vecnorm(rim3(arc2,1:2), 2, 2)), near = arc1; else, near = arc2; end
Rfar = 80; th = linspace(aMax, aMin, 80)';
shadow = [rim3(near, 1:2); Rfar*[cos(th), sin(th)]];
fill(ax, shadow(:,1), shadow(:,2), pal('bad'), 'FaceAlpha', 0.10, 'EdgeColor', 'none');
for t = 1:L.N
    P = L.outline{t};
    patch(ax, P(:,1), P(:,2), pal('rf'), 'FaceAlpha', 0.35, 'EdgeColor', pal('rf'), 'LineWidth', 0.3);
end
plot(ax, rim3(near,1), rim3(near,2), '-', 'Color', pal('g1'), 'LineWidth', 4);
plot(ax, [0 Rfar*cos(aMin)], [0 Rfar*sin(aMin)], '--', 'Color', pal('bad'), 'LineWidth', 1);
plot(ax, [0 Rfar*cos(aMax)], [0 Rfar*sin(aMax)], '--', 'Color', pal('bad'), 'LineWidth', 1);
plot(ax, 0, 0, 'o', 'MarkerFaceColor', pal('or'), 'MarkerEdgeColor', 'k', 'MarkerSize', 9);
text(ax, 1.2, 0, 'focus / bus', 'HorizontalAlignment', 'left', 'FontSize', 9, ...
     'VerticalAlignment', 'middle');
text(ax, 0, L.yExt(2) + 5, {'anchors in the red zone: a straight leg from the focus', ...
     'crosses the reflected beam in front of the dish'}, 'Color', pal('bad'), ...
     'HorizontalAlignment', 'center', 'FontSize', 10, 'FontWeight', 'bold');
text(ax, 0, L.yExt(1) - 5.0, {'green: only rim reachable without blockage', '(lower edge, between the tangent lines)'}, ...
     'Color', pal('g1'), 'HorizontalAlignment', 'center', 'FontSize', 10, 'FontWeight', 'bold', ...
     'VerticalAlignment', 'top');
text(ax, L.xExt(1) - 12.5, 26, {'beside the aperture the space', 'is free, but a straight leg', 'cannot reach it: dog-leg (A2)'}, ...
     'Color', pal('g1'), 'HorizontalAlignment', 'left', 'FontSize', 9, 'FontWeight', 'bold');
xlim(ax, [L.xExt(1) - 14, L.xExt(2) + 14]); ylim(ax, [-9, L.yExt(2) + 9]);
xlabel(ax, 'x [m]'); ylabel(ax, 'y [m]');
title(ax, '(b) Front view (from the Earth): reachable anchors for straight legs');
figs(end+1) = f; figNames{end+1} = '10_rf_keepout';


%% 6.2 Figure 2 - the concepts in 3-D
f = new_fig(1800, 1000);
tl = tiledlayout(f, 2, 4, 'TileSpacing', 'tight', 'Padding', 'compact');
title(tl, 'Support concepts: red members block the RF path, dark members are clear, grey = back structure', ...
      'FontWeight', 'bold');
for ic = 1:nC
    ax = nexttile(tl);
    draw_concept_3d(ax, C(ic), scene);
    title(ax, {sprintf('%s - %s', C(ic).tag, C(ic).name), ...
               sprintf('blockage %.2f %% (%.2f dB), margin %.2f m', 100*C(ic).eta, C(ic).lossdB, C(ic).gap)}, ...
          'FontSize', 10);
end
ax = nexttile(tl); axis(ax, 'off'); hold(ax, 'on');
hL = [plot(ax, NaN, NaN, '-', 'Color', pal('bad'), 'LineWidth', 3), ...
      plot(ax, NaN, NaN, '-', 'Color', pal('tx'), 'LineWidth', 3), ...
      plot(ax, NaN, NaN, '-', 'Color', pal('gr'), 'LineWidth', 1), ...
      patch(ax, NaN, NaN, pal('rf'), 'FaceAlpha', 0.3, 'EdgeColor', 'none'), ...
      patch(ax, NaN, NaN, pal('g2'), 'EdgeColor', 'none'), ...
      patch(ax, NaN, NaN, pal('or'), 'EdgeColor', 'k')];
legend(ax, hL, {'member that blocks', 'main member, clear', 'back structure (behind tiles)', ...
       'feed cone + reflected beam', 'reflector tiles', 'bus / feed'}, 'Location', 'west', 'FontSize', 11);
figs(end+1) = f; figNames{end+1} = '11_boom_concepts_3d';


%% 6.3 Figure 3 - blockage maps (aperture seen from the Earth)
f = new_fig(1800, 950);
tl = tiledlayout(f, 2, 4, 'TileSpacing', 'compact', 'Padding', 'loose');
cmap4 = [pal('g3'); pal('or'); pal('rf'); pal('bad')];
for ic = 1:nC
    ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); axis(ax, 'off');
    code = 1 + C(ic).mIn + 2*C(ic).mOut;        % 1 clear, 2 feed side, 3 beam side, 4 both
    M = nan(size(Xg)); M(inAp) = code;
    image(ax, Xg(1,:), Yg(:,1), M, 'CDataMapping', 'scaled', 'AlphaData', ~isnan(M));
    colormap(ax, cmap4); clim(ax, [0.5 4.5]);
    plot(ax, rim3([1:end 1],1), rim3([1:end 1],2), '-', 'Color', pal('g1'), 'LineWidth', 0.8);
    Sg = C(ic).seg;
    for m = find(Sg(:,8) == 1)'
        plot(ax, Sg(m,[1 4]), Sg(m,[2 5]), '-', 'Color', [pal('tx') 0.6], 'LineWidth', 1);
    end
    plot(ax, 0, 0, 'o', 'MarkerFaceColor', pal('or'), 'MarkerEdgeColor', 'k', 'MarkerSize', 6);
    xlim(ax, [L.xExt(1) - 4, L.xExt(2) + 4]); ylim(ax, [-4, L.yExt(2) + 1]);
    title(ax, {sprintf('%s - %s', C(ic).tag, C(ic).name), ...
               sprintf('feed side %.2f %%, beam side %.2f %%', 100*C(ic).etaIn, 100*C(ic).etaOut)}, ...
          'FontSize', 10);
end
ax = nexttile(tl); axis(ax, 'off'); hold(ax, 'on');
hL = gobjects(1, 4);
for q = 1:4, hL(q) = patch(ax, NaN, NaN, cmap4(q,:), 'EdgeColor', 'none'); end
hL(5) = plot(ax, NaN, NaN, '-', 'Color', pal('tx'), 'LineWidth', 1);
legend(ax, hL, {'clear aperture', 'blocked on the feed side (incoming)', ...
       'blocked on the beam side (outgoing)', 'blocked on both', 'main members (projection)'}, ...
       'Location', 'west', 'FontSize', 11);
title(ax, {'Aperture seen from the Earth:', 'blocked part and main members', 'projected along the axis'}, ...
      'FontSize', 11);
figs(end+1) = f; figNames{end+1} = '12_blockage_maps';


%% 6.4 Figure 4 - comparison
f = new_fig(1500, 560);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
xt = {C.tag};
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
Bv = 100*[[C.etaIn]', [C.etaOut]', [C.eta]'];
b = bar(ax, 1:nC, Bv, 'grouped', 'EdgeColor', 'none');
b(1).FaceColor = pal('or'); b(2).FaceColor = pal('rf'); b(3).FaceColor = pal('tx');
for ic = 1:nC
    text(ax, ic + b(3).XOffset, Bv(ic,3), sprintf('%.2f', Bv(ic,3)), 'HorizontalAlignment', 'center', ...
         'VerticalAlignment', 'bottom', 'FontSize', 9);
end
set(ax, 'XTick', 1:nC, 'XTickLabel', xt, 'YLim', [0, 1.15*max(Bv(:,3)) + 0.05]);
ylabel(ax, 'blocked aperture [%]');
legend(ax, {'feed side (incoming)', 'beam side (outgoing)', 'total'}, 'Location', 'northeast');
title(ax, '(a) Blockage (uniform illumination)');
ax = nexttile(tl); hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');
b = bar(ax, 1:nC, [[C.lenMain]', [C.lenBack]'], 'stacked', 'EdgeColor', 'none');
b(1).FaceColor = pal('tx'); b(2).FaceColor = pal('gr') + 0.6*(1 - pal('gr'));
set(ax, 'XTick', 1:nC, 'XTickLabel', xt);
ylabel(ax, 'total member length [m]');
legend(ax, {'main load path', 'back structure (simplified)'}, 'Location', 'northwest');
title(ax, '(b) Structure: length of members (mass / stiffness proxy)');
figs(end+1) = f; figNames{end+1} = '13_boom_comparison';


%% 6.5 Save
if saveFigs
    for i = 1:numel(figs)
        exportgraphics(figs(i), fullfile(outDir, [figNames{i} '.png']), 'Resolution', 200);
    end
    fprintf('\nFigures saved in folder "%s".\n', outDir);
end


%% ========================================================================
%  LOCAL FUNCTIONS
%  ========================================================================

function c = mk(tag, name, note, sg, busAt)
c = struct('tag', tag, 'name', name, 'note', note, 'seg', sg, 'busAt', busAt);
end


function s = seg(Pa, Pb, d, role)
% One straight member: [A B diameter role].
s = [Pa, Pb, d, role];
end


function s = poly_segs(P, d, role)
% Members joining consecutive points of a polyline.
s = [P(1:end-1,:), P(2:end,:), d*ones(size(P,1)-1,1), role*ones(size(P,1)-1,1)];
end


function P = to_surface(uv, G)
% Tiling-plane coordinates -> paraboloid, along the plane normal (as in antenna_tiling.m).
Q = G.P0 + uv(:,1)*G.e1 + uv(:,2)*G.e2;
n = G.n; F = G.F;
A = (n(1)^2 + n(2)^2) / (4*F);
B = 2*(Q(:,1)*n(1) + Q(:,2)*n(2)) / (4*F) - n(3);
C = (Q(:,1).^2 + Q(:,2).^2) / (4*F) - Q(:,3);
sq = sqrt(B.^2 - 4*A*C);
t1 = (-B + sq) / (2*A);  t2 = (-B - sq) / (2*A);
t = t1;  i = abs(t2) < abs(t1);  t(i) = t2(i);
P = Q + t*n;
end


function n = surf_normal(P, F)
% Unit normal of the paraboloid, pointing to the reflecting (focus) side.
n = [-P(:,1)/(2*F), -P(:,2)/(2*F), ones(size(P,1),1)];
n = n ./ vecnorm(n, 2, 2);
end


function P = to_back(xy, F, off)
% Points of the paraboloid above (x, y), moved 'off' behind the surface.
S = [xy, (xy(:,1).^2 + xy(:,2).^2)/(4*F)];
P = S - off*surf_normal(S, F);
end


function V = hex_vertices(s)
a = s/sqrt(3);
ang = (30:60:330)' * pi/180;
V = a*[cos(ang), sin(ang)];
end


function Q = densify(P, m)
% m points per edge of a closed polygon.
n = size(P, 1); Q = zeros(n*m, 2); f = (0:m-1)'/m;
for i = 1:n
    j = mod(i, n) + 1;
    Q((i-1)*m + (1:m), :) = P(i,:) + f*(P(j,:) - P(i,:));
end
end


function idx = cyc(i, j, n)
% Indices from i to j going forward around a closed loop of n points.
if j >= i, idx = i:j; else, idx = [i:n, 1:j]; end
end


function tf = fully_behind(Pa, Pb, r, F)
% True if the whole member lies behind the paraboloid (outside the convex
% region z > (x^2+y^2)/4F that contains both RF volumes).
S = Pa + linspace(0, 1, 40)'*(Pb - Pa);
tf = all(S(:,3) < (S(:,1).^2 + S(:,2).^2)/(4*F) - r);
end


function hit = feed_shadow(P1, d1, a, Pa, Pb, r)
% Rays P1 + s d1 (s in [0,1]) passing within r of the member Pa-Pb.
% Closest points of two segments (Ericson, Real-Time Collision Detection),
% vectorised over the rays.
d2 = Pb - Pa; e = d2*d2';
rr = P1 - Pa;
b = d1*d2'; c = sum(d1.*rr, 2); f = rr*d2';
den = a*e - b.^2;
s = zeros(size(a));
ok = den > 1e-12;
s(ok) = min(max((b(ok).*f(ok) - c(ok)*e)./den(ok), 0), 1);
t = (b.*s + f)/e;
lo = t < 0;  t(lo) = 0;  s(lo) = min(max(-c(lo)./a(lo), 0), 1);
hi = t > 1;  t(hi) = 1;  s(hi) = min(max((b(hi) - c(hi))./a(hi), 0), 1);
D = P1 + s.*d1 - (Pa + t.*d2);
hit = sum(D.^2, 2) <= r^2;
end


function hit = beam_shadow(Pxy, zs, Pa, Pb, r)
% Aperture samples covered by the member seen along the axis, with the
% member in front of the surface (inside the reflected beam).
hit = false(size(zs));
lo = min(Pa(1:2), Pb(1:2)) - r; hi = max(Pa(1:2), Pb(1:2)) + r;
in = find(Pxy(:,1) >= lo(1) & Pxy(:,1) <= hi(1) & Pxy(:,2) >= lo(2) & Pxy(:,2) <= hi(2));
if isempty(in), return; end
q = Pxy(in, :);
wv = Pb(1:2) - Pa(1:2); L2 = wv*wv';
if L2 < 1e-12
    t = double(Pb(3) > Pa(3))*ones(numel(in), 1);
else
    t = min(max(((q - Pa(1:2))*wv')/L2, 0), 1);
end
dist2 = sum((q - (Pa(1:2) + t.*wv)).^2, 2);
zt = Pa(3) + t*(Pb(3) - Pa(3));
hit(in) = dist2 <= r^2 & zt > zs(in);
end


function g = rf_gap(P1, d1, a, Pxy, zs, Pa, Pb, r)
% Smallest gap between the member surface (radius r) and the RF volumes:
% the feed rays, and the reflected beam (samples where the member is in front).
d2 = Pb - Pa; e = d2*d2';
rr = P1 - Pa;
b = d1*d2'; c = sum(d1.*rr, 2); f = rr*d2';
den = a*e - b.^2;
s = zeros(size(a)); ok = den > 1e-12;
s(ok) = min(max((b(ok).*f(ok) - c(ok)*e)./den(ok), 0), 1);
t = (b.*s + f)/e;
lo = t < 0;  t(lo) = 0;  s(lo) = min(max(-c(lo)./a(lo), 0), 1);
hi = t > 1;  t(hi) = 1;  s(hi) = min(max((b(hi) - c(hi))./a(hi), 0), 1);
gFeed = sqrt(min(sum((P1 + s.*d1 - (Pa + t.*d2)).^2, 2))) - r;
wv = Pb(1:2) - Pa(1:2); L2 = max(wv*wv', 1e-12);
t = min(max(((Pxy - Pa(1:2))*wv')/L2, 0), 1);
zt = Pa(3) + t*(Pb(3) - Pa(3));
dist = sqrt(sum((Pxy - (Pa(1:2) + t.*wv)).^2, 2));
front = zt > zs;
gBeam = inf;
if any(front), gBeam = min(dist(front)) - r; end
g = min(gFeed, gBeam);
end


function draw_concept_3d(ax, Ci, sc)
% One concept in 3-D. Plot coordinates are (x, z, y) so that y is vertical.
hold(ax, 'on'); axis(ax, 'equal'); axis(ax, 'off');
X = @(P) P(:,1); Y = @(P) P(:,3); Z = @(P) P(:,2);
% reflector
patch(ax, 'Faces', sc.F, 'Vertices', sc.V(:, [1 3 2]), 'FaceColor', pal('g2'), 'EdgeColor', 'none', ...
      'FaceLighting', 'gouraud', 'AmbientStrength', 0.5, 'DiffuseStrength', 0.6, 'SpecularStrength', 0.1);
R = sc.rim; n = size(R, 1);
plot3(ax, X(R([1:end 1],:)), Y(R([1:end 1],:)), Z(R([1:end 1],:)), '-', 'Color', pal('g1'), 'LineWidth', 1);
% feed cone and reflected beam (translucent)
Vc = [sc.focus; R];
Fc = [ones(n,1), (2:n+1)', [3:n+1, 2]'];
patch(ax, 'Faces', Fc, 'Vertices', Vc(:, [1 3 2]), 'FaceColor', pal('rf'), 'FaceAlpha', 0.10, ...
      'EdgeColor', 'none', 'FaceLighting', 'none');
Rt = [R(:,1:2), sc.zTop*ones(n,1)];
Vb = [R; Rt];
Fb = [(1:n)', [2:n, 1]', [n+2:2*n, n+1]', (n+1:2*n)'];
patch(ax, 'Faces', Fb, 'Vertices', Vb(:, [1 3 2]), 'FaceColor', pal('rf'), 'FaceAlpha', 0.035, ...
      'EdgeColor', 'none', 'FaceLighting', 'none');
% members
Sg = Ci.seg; hs = Ci.hitSeg;
for grp = 1:3
    switch grp
        case 1, k = find(Sg(:,8) == 2 & ~hs); col = pal('gr'); lw = 0.7;
        case 2, k = find(Sg(:,8) == 1 & ~hs); col = pal('tx'); lw = 2.5;
        case 3, k = find(hs);                 col = pal('bad'); lw = 2.8;
    end
    if isempty(k), continue; end
    xs = [Sg(k,1), Sg(k,4), nan(numel(k),1)]';
    ys = [Sg(k,3), Sg(k,6), nan(numel(k),1)]';
    zs = [Sg(k,2), Sg(k,5), nan(numel(k),1)]';
    plot3(ax, xs(:), ys(:), zs(:), '-', 'Color', col, 'LineWidth', lw);
end
% bus (at the focus) or bus behind + feed
if strcmp(Ci.busAt, 'focus')
    draw_box(ax, sc.busC, sc.busAx, pal('or'));
else
    draw_box(ax, sc.busD, sc.busHalf*eye(3), pal('or'));
    u0 = sc.busAx(2,:)/norm(sc.busAx(2,:));
    draw_box(ax, sc.focus - 0.3*u0, 0.3*eye(3), pal('or'));
end
view(ax, 205, 18);
camlight(ax, 'headlight'); material(ax, 'dull');
axis(ax, 'tight');
end


function draw_box(ax, c, Ax, col)
% Box with centre c and half-axes in the rows of Ax, plotted in (x, z, y).
sgn = [-1 -1 -1; 1 -1 -1; 1 1 -1; -1 1 -1; -1 -1 1; 1 -1 1; 1 1 1; -1 1 1];
V = c + sgn*Ax;
Fb = [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8];
patch(ax, 'Faces', Fb, 'Vertices', V(:, [1 3 2]), 'FaceColor', col, 'EdgeColor', 'k', 'FaceLighting', 'flat');
end


function draw_box2d(ax, sc, col)
% Side view (z, y) of the bus box: convex hull of its corners.
sgn = [-1 -1 -1; 1 -1 -1; 1 1 -1; -1 1 -1; -1 -1 1; 1 -1 1; 1 1 1; -1 1 1];
V = sc.busC + sgn*sc.busAx;
k = convhull(V(:,3), V(:,2));
patch(ax, V(k,3), V(k,2), col, 'EdgeColor', 'k');
end


function c = pal(name)
switch name
    case 'g1',  c = [44 95 45]/255;      % dark green
    case 'g2',  c = [154 188 101]/255;   % mid green
    case 'g3',  c = [201 216 182]/255;   % light green
    case 'or',  c = [180 83 9]/255;      % orange (bus, feed, feed-side blockage)
    case 'gr',  c = [107 114 128]/255;   % grey
    case 'tx',  c = [26 26 26]/255;      % text, clear members
    case 'rf',  c = [37 99 160]/255;     % blue (RF volumes, beam-side blockage)
    case 'bad', c = [185 28 28]/255;     % red (blocking)
end
end


function f = new_fig(w, h)
f = figure('Color', 'w', 'Units', 'pixels', 'Position', [40 40 w h]);
end
