%% ANTENNA_FEM - parametric Nastran model of the 30 m tiled reflector, ready for SDTlib
%
% PURPOSE
%   Build the finite element model of the reflector ALONE (no boom): 91
%   curved hexagonal sandwich tiles joined by one latch per shared edge.
%   The script writes the Nastran deck antenna_30m.bdf (SOL 103, normal
%   modes of the reflector clamped at ONE node), runs MSC Nastran and saves
%   the node map needed to use the result in SDTlib.
%
% RULES TAKEN FROM THE SDTlib WORKSHOP (Part II) AND FROM Patran/boom.bdf
%   1. The structure is clamped (6 DOF) in ONE AND ONLY ONE node: the parent
%      node P. Here P = grid 1 = centre of the lowest tile.
%   2. The .bdf is in SMALL field format (8-character fields): SDTlib reads
%      the GRID cards by fixed columns to get the positions of P and C.
%   3. Case control:  MEFFMASS(ALL,GRID=P)=YES   participation factors at P
%                     VECTOR(SORT1,REAL)=ALL      modal shapes of every node
%   4. Bulk data:     PARAM,GRDPNT,P              mass / inertia about P
%                     PARAM,COUPMASS,1            coupled mass
%                     PARAM,POST,0                XDB output (as boom.bdf)
%                     EIGRL (Lanczos), mass normalisation
%   5. P is at the ORIGIN of the basic frame, as in every SDTlib example.
%   No ASET/BSET/CSET is needed: with a single interface node the modes
%   clamped at P plus the rigid-body mass matrix at P (GPWG) and the modal
%   participation factors ARE the Craig-Bampton model of the appendage.
%   The child nodes C are not Nastran cards: they are the grid numbers given
%   to the SDTlib block ("N ports Nastran body"). Here C = grids 2 ... 91 =
%   centres of the other tiles (grid number = tile number).
%   For SDTlib use fem/antenna_30m.bdf with fem/antenna_30m_sdt.f06, a
%   compact copy of the f06 written in Section 12 (same data, ~80x faster
%   to import).
%
% UNITS: pure SI (m, kg, s, N, Pa, N/m, N.m/rad), same as Patran/boom.bdf.
%
% FRAMES
%   Paraboloid frame (antenna_tiling.m): vertex at the origin, axis +z,
%   offset towards +y, z = (x^2+y^2)/4F, focus at (0, 0, F).
%   FEM frame (Nastran basic frame) = paraboloid frame translated to P:
%       X_fem = X_paraboloid - P_paraboloid            (axes stay parallel)
%
% NUMBERING
%   tile t = 1 ... N        tile 1 = lowest tile (parent), then bottom to top
%   grid t                  centre node of tile t   (1 = P, 2 ... N = C)
%   grid 1000 t + i         other shell nodes of tile t
%   grid 900000 + 2e-1, 2e  the two coincident nodes of latch e
%   CQUAD4 1000 t + q, CBUSH 500000 + e, RBE2 600000 + ..., CONM2 800000 + ...
%
% MODELLING CHOICES
%   * Tile: curved shell on the paraboloid, CQUAD4 + PCOMP + MAT8, sandwich
%     CFRP skin / aluminium honeycomb / CFRP skin. Each quasi-isotropic skin
%     [0/45/-45/90]s is one equivalent in-plane isotropic layer (exact for
%     the membrane stiffness, which governs the sandwich bending).
%   * Latch: ONE per shared edge, at the edge midpoint, across the gap. Two
%     coincident nodes at the gap centre, each tied by an RBE2 to the mid
%     node of its tile edge and to its neighbours along the edge (the latch
%     bracket), joined by a 6-DOF CBUSH in a local frame (CORD2R):
%         x = across the gap (tile A -> tile B), y = along the edge,
%         z = normal to the reflector
%     plus a CONM2 on each node (half latch mass each).
%   * Interface: P is the centre node of the lowest tile; an RBE2 ties the
%     surrounding ring of shell nodes to it (the boom fitting). Clamping a
%     bare shell node would leave the rotation about the shell normal
%     without real stiffness.
%
% REQUIREMENTS: MATLAB R2020a or later; MSC Nastran 2022.2 for Section 11.

clear; close all; clc;


%% 1. INPUTS
% --- geometry (same meaning as in antenna_tiling.m)
D_eq       = 30.0;            % equivalent projected aperture diameter [m]
F          = 21.0;            % focal length [m]
h_c        = 3.0;             % clearance of the lower edge [m]
k_rings    = 5;               % rings of tiles -> N = 1 + 3k(k+1) = 91
gap        = 0.020;           % gap between adjacent tile edges, in the tiling plane [m]
tiling     = 'vertex-down';   % 'vertex-down' (one lowest tile on x = 0) or 'flat-bottom'
nSub       = 6;               % elements along each tile edge (EVEN and >= 4: a node at mid edge)

% --- sandwich tile (CFRP skins + aluminium honeycomb)
t_skin     = 0.60e-3;         % thickness of ONE skin [m]
E_skin     = 65e9;            % in-plane modulus of the quasi-isotropic skin [Pa]
nu_skin    = 0.30;            % Poisson ratio of the skin [-]
rho_skin   = 1600;            % skin density [kg/m^3]
t_core     = 22e-3;           % honeycomb thickness [m]
rho_core   = 40;              % honeycomb density [kg/m^3]
G_core     = 200e6;           % honeycomb transverse shear moduli G13 = G23 [Pa]
E_core     = 1e6;             % honeycomb in-plane modulus (negligible) [Pa]
nsm        = 0.90;            % non-structural mass: adhesive, inserts, edge close-outs,
                              % reflective coating, thermal hardware [kg/m^2]

% --- latches (one per shared edge)
%            across-gap  along-edge  normal   | twist   fold    drilling
K_latch    = [1e7,        1e7,        1e7,      1e4,    1e4,    1e4];   % [N/m N/m N/m | N.m/rad x3]
m_latch    = 0.90;            % mass of one latch mechanism (both halves) [kg]
nFoot      = 1;               % edge nodes tied to the latch on EACH side of the mid node

% --- interface with the future boom
hubRings   = 1;               % rings of shell nodes around P tied to P by the RBE2

% --- analysis and files
nModes     = 40;              % number of normal modes (EIGRL)
jobName    = 'antenna_30m';
femDir     = fullfile(fileparts(mfilename('fullpath')), 'fem');
figDir     = fullfile(fileparts(mfilename('fullpath')), 'figures');
runNastran = true;            % false: only write the deck
nastranExe = 'C:\Program Files\MSC.Software\MSC_Nastran\2022.2\bin\nastran.exe';
nastranMem = '2gb';
% The Nastran 2022.2 launcher crashes on Windows builds without WMIC: it is
% started through a small shim that answers its "wmic" query (see the source
% in tools/nastran_shim). Set to '' to start the launcher directly.
nastranShim = fullfile(fileparts(mfilename('fullpath')), 'tools', 'nastran_shim', 'nastran_comspec_shim.exe');

assert(mod(nSub, 2) == 0 && nSub >= 4, 'nSub must be even and >= 4.');
assert(nFoot >= 1 && nFoot <= nSub/2 - 1, 'nFoot must leave the tile corners free.');
assert(hubRings >= 1 && hubRings <= nSub/2 - nFoot, 'hubRings too large for this mesh.');


%% 2. GEOMETRY: tile size and position of the tiling plane
% Same inverse sizing as antenna_tiling.m: for the given number of rings
% find the tile size s and the tiling centre y_c such that the projected
% area is exactly that of a D_eq circle and the lowest point is at h_c.

rot  = strcmp(tiling, 'vertex-down');
opts = optimset('TolX', 1e-12, 'Display', 'off');
N    = 1 + 3*k_rings*(k_rings + 1);
s0   = sqrt(pi*D_eq^2/4 / (N*sqrt(3)/2));
resD = @(s) aperture_Deq(s, clearance_yc(s, k_rings, F, gap, h_c, 12, opts, rot), ...
                         k_rings, F, gap, 12, rot) - D_eq;
s    = fzero(resD, [0.6*s0, 1.6*s0], opts);
yc   = clearance_yc(s, k_rings, F, gap, h_c, 12, opts, rot);
G    = tiling_frame(yc, F);
a    = s/sqrt(3);                 % tile side
pitch = s + gap;                  % lattice pitch
hEl  = a/nSub;                    % element size along the tile edge

fprintf('==================== 2. GEOMETRY ====================\n');
fprintf('Tiles N = %d (k = %d, %s), s = %.4f m, side a = %.4f m, pitch %.4f m\n', ...
        N, k_rings, tiling, s, a, pitch);
fprintf('Tiling centre y_c = %.4f m, focal length F = %.2f m\n', yc, F);
designFile = fullfile(fileparts(mfilename('fullpath')), 'antenna_design.mat');
if isfile(designFile)       % consistency with the design produced by antenna_tiling.m
    Dd = load(designFile, 'L');
    fprintf('Check against antenna_design.mat: ds = %.1e m, dy_c = %.1e m, k = %d\n', ...
            s - Dd.L.s, yc - Dd.L.yc, Dd.L.k);
    if abs(s - Dd.L.s) > 1e-6 || Dd.L.k ~= k_rings
        warning('The FEM geometry differs from antenna_design.mat (different inputs?).');
    end
end


%% 3. TILES: numbering and neighbours
% Tile 1 is the lowest tile (its centre has the smallest y on the reflector);
% the others follow from bottom to top, left to right. Two tiles share an
% edge when their centres are one pitch apart: each such pair gets a latch.

Cuv = hex_centres(pitch, k_rings, rot);                 % centres in the tiling plane
Cs  = to_surface(Cuv, G);                               % centres on the paraboloid
[~, order] = sortrows(round([Cs(:,2), Cs(:,1)], 6));
Cuv = Cuv(order, :);  Cs = Cs(order, :);
assert(abs(Cs(1,1)) < 1e-9 || ~rot, 'The lowest tile is expected on the plane x = 0.');

Dc = sqrt((Cuv(:,1) - Cuv(:,1)').^2 + (Cuv(:,2) - Cuv(:,2)').^2);
[tA, tB] = find(triu(abs(Dc - pitch) < 1e-6*pitch));    % shared edges, tA < tB
nLatch = numel(tA);
assert(nLatch == 9*k_rings^2 + 3*k_rings, 'Unexpected number of shared edges.');

fprintf('\n==================== 3. TILES ====================\n');
fprintf('Parent tile 1: centre at (%.3f, %.3f, %.3f) m in the paraboloid frame\n', Cs(1,:));
fprintf('Shared edges = latches: %d\n', nLatch);


%% 4. MESH OF THE TILES
% Every hexagon is split into 3 rhombi (centre + two adjacent sectors), each
% meshed with nSub x nSub CQUAD4: all tiles have the same regular mesh, with
% nSub+1 nodes on every edge (so one node sits exactly at mid edge). The
% planar mesh is projected on the paraboloid along the tiling-plane normal:
% the shell mid-surface lies on the reflecting surface.

[Pl, Ql] = hex_quad_mesh(s, nSub, rot);     % local nodes (u,v) and quads of one tile
nnT = size(Pl, 1);  neT = size(Ql, 1);
[~, iCen] = min(sum(Pl.^2, 2));             % local index of the tile centre
locId = zeros(nnT, 1);                      % local running index of the non-centre nodes
locId(setdiff(1:nnT, iCen)) = 1:nnT-1;

gridId  = zeros(nnT, N);                    % grid number of local node i of tile t
Xp      = zeros(nnT, 3, N);                 % coordinates in the paraboloid frame
for t = 1:N
    gridId(:, t)  = 1000*t + locId;
    gridId(iCen, t) = t;
    Xp(:, :, t)   = to_surface(Cuv(t, :) + Pl, G);
end
P_gp = 1;                                   % parent node  = centre of tile 1
C_gp = (2:N)';                              % child nodes  = centres of the other tiles
origin = Xp(iCen, :, 1);                    % P in the paraboloid frame -> FEM origin

fprintf('\n==================== 4. MESH ====================\n');
fprintf('Per tile: %d nodes, %d CQUAD4 (element size %.3f m)\n', nnT, neT, hEl);
fprintf('Shell nodes %d, shell elements %d\n', nnT*N, neT*N);


%% 5. LATCHES
% For the pair (A, B): d = unit vector from A to B in the tiling plane. The
% facing edges have their midpoints at C_A + (s/2) d and C_B - (s/2) d; the
% bracket nodes are their neighbours along the edge (direction e = d rotated
% by 90 deg, spacing a/nSub). The latch nodes sit at the centre of the gap.

latch = struct('tA', num2cell(tA), 'tB', num2cell(tB), 'gA', [], 'gB', [], ...
               'footA', [], 'footB', [], 'X', [], 'ex', [], 'ey', [], 'ez', []);
for e = 1:nLatch
    d  = (Cuv(tB(e), :) - Cuv(tA(e), :))/pitch;
    ed = [-d(2), d(1)];
    q  = (-nFoot:nFoot)';                                % mid node and bracket nodes
    iA = local_index(Pl,  (s/2)*d + q*hEl*ed);
    iB = local_index(Pl, -(s/2)*d + q*hEl*ed);
    Xa = Xp(iA(nFoot+1), :, tA(e));  Xb = Xp(iB(nFoot+1), :, tB(e));
    Xm = (Xa + Xb)/2;
    ex = (Xb - Xa)/norm(Xb - Xa);                        % across the gap
    nz = surf_normal(Xm, F);
    ez = nz - (nz*ex')*ex;  ez = ez/norm(ez);            % reflector normal
    ey = cross(ez, ex);                                  % along the edge
    latch(e).gA = 900000 + 2*e - 1;   latch(e).gB = 900000 + 2*e;
    latch(e).footA = gridId(iA, tA(e))';  latch(e).footB = gridId(iB, tB(e))';
    latch(e).X = Xm;  latch(e).ex = ex;  latch(e).ey = ey;  latch(e).ez = ez;
end
gapReal = arrayfun(@(e) norm(Xp(local_index(Pl, (s/2)*(Cuv(tB(e),:) - Cuv(tA(e),:))/pitch), :, tA(e)) - ...
                             Xp(local_index(Pl, -(s/2)*(Cuv(tB(e),:) - Cuv(tA(e),:))/pitch), :, tB(e))), 1:nLatch);

% connectivity check: every tile must be reachable from tile 1 through latches
adj = sparse([tA; tB], [tB; tA], 1, N, N);
reach = false(N, 1); reach(1) = true; front = 1;
while ~isempty(front)
    nb = find(any(adj(front, :), 1)' & ~reach);
    reach(nb) = true; front = nb;
end
assert(all(reach), 'Some tiles are not connected to the parent tile.');

fprintf('\n==================== 5. LATCHES ====================\n');
fprintf('%d latches, gap on the curved surface %.1f ... %.1f mm\n', nLatch, 1e3*min(gapReal), 1e3*max(gapReal));
fprintf('Each latch: 2 nodes + CBUSH + 2 RBE2 (%d shell nodes each) + 2 CONM2 (%.2f kg each)\n', ...
        2*nFoot + 1, m_latch/2);
fprintf('All %d tiles are connected to the parent tile.\n', N);


%% 6. INTERFACE NODE P AND ITS RIGID FITTING
% P = centre node of tile 1. The RBE2 makes the first hubRings rings of shell
% nodes around it (radius hubRings * a/nSub) rigid with P.

rLoc   = sqrt(sum((Pl - Pl(iCen, :)).^2, 2));
iHub   = find(rLoc > 1e-9 & rLoc <= hubRings*hEl*(1 + 1e-6));
hubDep = gridId(iHub, 1)';
fprintf('\n==================== 6. INTERFACE ====================\n');
fprintf('Parent node P = grid %d, RBE2 to %d shell nodes (fitting radius %.3f m)\n', ...
        P_gp, numel(hubDep), hubRings*hEl);
fprintf('Child nodes C = grids %d ... %d (tile centres)\n', C_gp(1), C_gp(end));


%% 7. FEM FRAME AND MASS BUDGET (independent of Nastran)
% Translation to the FEM frame, then mass, centre of gravity and inertia
% about P from the element areas: used later to check the Nastran GPWG.

Xf = Xp - origin;                                        % shell nodes, FEM frame
arealMass = 2*t_skin*rho_skin + t_core*rho_core + nsm;   % [kg/m^2]
mEl = zeros(neT, N); cEl = zeros(neT, 3, N);
for t = 1:N
    X1 = Xf(Ql(:,1), :, t); X2 = Xf(Ql(:,2), :, t); X3 = Xf(Ql(:,3), :, t); X4 = Xf(Ql(:,4), :, t);
    A1 = 0.5*vecnorm(cross(X2 - X1, X3 - X1, 2), 2, 2);
    A2 = 0.5*vecnorm(cross(X3 - X1, X4 - X1, 2), 2, 2);
    mEl(:, t) = arealMass*(A1 + A2);
    cEl(:, :, t) = (A1.*(X1 + X2 + X3)/3 + A2.*(X1 + X3 + X4)/3)./(A1 + A2);
end
mPts = [mEl(:); m_latch*ones(nLatch, 1)];
xPts = [reshape(permute(cEl, [1 3 2]), [], 3); vertcat(latch.X) - origin];
budget.mass   = sum(mPts);
budget.cg     = sum(mPts.*xPts, 1)/budget.mass;                       % from P
budget.I_P    = point_inertia(mPts, xPts);                            % about P
budget.I_cg   = point_inertia(mPts, xPts - budget.cg);                % about the CG
budget.area   = sum(mEl(:))/arealMass;
budget.arealMass = arealMass;

fprintf('\n==================== 7. MASS BUDGET ====================\n');
fprintf('Sandwich: skins 2 x %.2f mm, core %.1f mm -> total thickness %.1f mm\n', ...
        1e3*t_skin, 1e3*t_core, 1e3*(2*t_skin + t_core));
fprintf('Areal mass: skins %.2f + core %.2f + non-structural %.2f = %.2f kg/m^2\n', ...
        2*t_skin*rho_skin, t_core*rho_core, nsm, arealMass);
fprintf('Surface %.1f m^2 -> tiles %.0f kg, latches %.0f kg, TOTAL %.1f kg\n', ...
        budget.area, sum(mEl(:)), nLatch*m_latch, budget.mass);
fprintf('Centre of gravity from P: (%.3f, %.3f, %.3f) m\n', budget.cg);
fprintf('Bending stiffness of the sandwich D = %.3g N.m\n', ...
        E_skin*t_skin*(t_core + t_skin)^2/2/(1 - nu_skin^2));


%% 8. WRITE THE NASTRAN DECK (small field format)
% The executive and case control sections reproduce Patran/boom.bdf, which
% is known to be read correctly by SDTlib.

if ~exist(femDir, 'dir'), mkdir(femDir); end
bdfFile = fullfile(femDir, [jobName '.bdf']);
fid = fopen(bdfFile, 'w');
fprintf(fid, '$ MSC.Nastran input file created by antenna_fem.m on %s\n', datestr(now)); %#ok<TNOW1,DATST>
fprintf(fid, '$ VLA %g m offset reflector: %d curved tiles, %d latches. Units: m, kg, s, N, Pa\n', D_eq, N, nLatch);
fprintf(fid, '$ Parent node P = grid %d (origin). Child nodes C = grids %d-%d (tile centres)\n', P_gp, C_gp(1), C_gp(end));
fprintf(fid, '$ Normal Modes Analysis\n');
fprintf(fid, 'SOL 103\nCEND\n');
fprintf(fid, '$ Global Case Control Data\n');
fprintf(fid, 'MEFFMASS(ALL,GRID=%d)=YES\n', P_gp);
fprintf(fid, 'TITLE = VLA REFLECTOR %dM - CLAMPED AT GRID %d\n', round(D_eq), P_gp);
fprintf(fid, 'ECHO = NONE\n');
fprintf(fid, 'SUBCASE 1\n   SUBTITLE=Default\n   METHOD = 1\n   SPC = 2\n   VECTOR(SORT1,REAL)=ALL\n');
fprintf(fid, 'BEGIN BULK\n');
fprintf(fid, 'PARAM   %s%s\n', fS('POST'), fI(0));
fprintf(fid, 'PARAM   %s%s\n', fS('COUPMASS'), fI(1));
fprintf(fid, 'PARAM   %s%s\n', fS('GRDPNT'), fI(P_gp));
fprintf(fid, 'PARAM   %s%s\n', fS('PRTMAXIM'), fS('YES'));
fprintf(fid, 'PARAM   %s%s\n', fS('K6ROT'), fR(100));
fprintf(fid, 'EIGRL   %s%s%s%s%s%s%s%s\n', fI(1), fB, fB, fI(nModes), fI(0), fB, fB, fS('MASS'));

fprintf(fid, '$ Sandwich tile: skin / honeycomb / skin (thickness m, non-structural mass kg/m2)\n');
fprintf(fid, 'PCOMP   %s%s%s\n', fI(1), fB, fR(nsm));
fprintf(fid, '        %s%s%s%s%s%s%s%s\n', fI(1), fR(t_skin), fR(0), fS('NO'), fI(2), fR(t_core), fR(0), fS('NO'));
fprintf(fid, '        %s%s%s%s\n', fI(1), fR(t_skin), fR(0), fS('NO'));
fprintf(fid, '$ MAT8 1: quasi-isotropic CFRP skin. MAT8 2: aluminium honeycomb core\n');
Gs = E_skin/(2*(1 + nu_skin));
fprintf(fid, 'MAT8    %s%s%s%s%s%s%s%s\n', fI(1), fR(E_skin), fR(E_skin), fR(nu_skin), fR(Gs), fR(Gs), fR(Gs), fR(rho_skin));
fprintf(fid, 'MAT8    %s%s%s%s%s%s%s%s\n', fI(2), fR(E_core), fR(E_core), fR(0.3), fR(E_core/2.6), fR(G_core), fR(G_core), fR(rho_core));
fprintf(fid, '$ Latch stiffness in its local frame: x across gap, y along edge, z normal\n');
fprintf(fid, 'PBUSH   %s%s%s%s%s%s%s%s\n', fI(1), fS('K'), fR(K_latch(1)), fR(K_latch(2)), fR(K_latch(3)), ...
        fR(K_latch(4)), fR(K_latch(5)), fR(K_latch(6)));

fprintf(fid, '$ Shell elements of the tiles\n');
for t = 1:N
    eid = 1000*t + (1:neT)';
    fprintf(fid, 'CQUAD4  %8d%8d%8d%8d%8d%8d\n', [eid, ones(neT,1), reshape(gridId(Ql, t), neT, 4)]');
end

fprintf(fid, '$ Latches: CBUSH between the two coincident latch nodes, RBE2 brackets, masses\n');
for e = 1:nLatch
    Le = latch(e);
    fprintf(fid, 'CBUSH   %8d%8d%8d%8d%s%s%s%8d\n', 500000 + e, 1, Le.gA, Le.gB, fB, fB, fB, e);
    write_rbe2(fid, 600000 + 2*e - 1, Le.gA, Le.footA);
    write_rbe2(fid, 600000 + 2*e,     Le.gB, Le.footB);
    fprintf(fid, 'CONM2   %8d%8d%s%s\n', 800000 + 2*e - 1, Le.gA, fB, fR(m_latch/2));
    fprintf(fid, 'CONM2   %8d%8d%s%s\n', 800000 + 2*e,     Le.gB, fB, fR(m_latch/2));
end

fprintf(fid, '$ Interface fitting: parent node P rigidly tied to the surrounding shell nodes\n');
write_rbe2(fid, 700001, P_gp, hubDep);

fprintf(fid, '$ Nodes of the Entire Model (FEM frame: origin at P, axes of the paraboloid)\n');
for t = 1:N
    for i = 1:nnT
        fprintf(fid, 'GRID    %8d%s%s%s%s\n', gridId(i, t), fB, fR(Xf(i,1,t)), fR(Xf(i,2,t)), fR(Xf(i,3,t)));
    end
end
for e = 1:nLatch
    X = latch(e).X - origin;
    fprintf(fid, 'GRID    %8d%s%s%s%s\n', latch(e).gA, fB, fR(X(1)), fR(X(2)), fR(X(3)));
    fprintf(fid, 'GRID    %8d%s%s%s%s\n', latch(e).gB, fB, fR(X(1)), fR(X(2)), fR(X(3)));
end

fprintf(fid, '$ Loads for Load Case : Default\n');
fprintf(fid, 'SPCADD  %s%s\n', fI(2), fI(1));
fprintf(fid, '$ Displacement Constraints of Load Set : clamped (parent node only)\n');
fprintf(fid, 'SPC1    %s%s%s\n', fI(1), fI(123456), fI(P_gp));

fprintf(fid, '$ Referenced Coordinate Frames (one per latch)\n');
for e = 1:nLatch
    Le = latch(e);  A0 = Le.X - origin;  B0 = A0 + Le.ez;  C0 = A0 + Le.ex;
    fprintf(fid, 'CORD2R  %8d%s%s%s%s%s%s%s\n', e, fB, fR(A0(1)), fR(A0(2)), fR(A0(3)), fR(B0(1)), fR(B0(2)), fR(B0(3)));
    fprintf(fid, '        %s%s%s\n', fR(C0(1)), fR(C0(2)), fR(C0(3)));
end
fprintf(fid, 'ENDDATA\n');
fclose(fid);

nGrid = nnT*N + 2*nLatch;
d = dir(bdfFile);
fprintf('\n==================== 8. DECK ====================\n');
fprintf('%s written (%.1f MB): %d GRID, %d CQUAD4, %d CBUSH, %d RBE2, %d CONM2, %d CORD2R\n', ...
        d.name, d.bytes/1e6, nGrid, neT*N, nLatch, 2*nLatch + 1, 2*nLatch, nLatch);


%% 9. SAVE THE MODEL MAP
% Everything needed downstream (SDTlib block, checks, RF post-processing):
% parent and child grids, tile centres and normals, node coordinates, the
% offset between the FEM and the paraboloid frames, the mass budget.

fem.jobName = jobName;  fem.bdfFile = bdfFile;  fem.f06File = fullfile(femDir, [jobName '.f06']);
fem.P_gp = P_gp;  fem.C_gp = C_gp;  fem.nModes = nModes;
fem.origin_in_paraboloid = origin;                 % X_paraboloid = X_fem + origin
fem.focus_fem = [0 0 F] - origin;                  % focus in the FEM frame
fem.F = F;  fem.D_eq = D_eq;  fem.h_c = h_c;  fem.k = k_rings;  fem.s = s;  fem.yc = yc;
fem.gap = gap;  fem.tiling = tiling;  fem.nSub = nSub;
fem.tile.id      = (1:N)';
fem.tile.centre  = squeeze(Xf(iCen, :, :))';       % tile centres, FEM frame [N x 3]
fem.tile.normal  = surf_normal(squeeze(Xp(iCen, :, :))', F);
fem.tile.uv      = Cuv;                            % centres in the tiling plane
fem.grid.id      = [gridId(:); reshape([[latch.gA]; [latch.gB]], [], 1)];
fem.grid.xyz     = [reshape(permute(Xf, [1 3 2]), [], 3); repelem(vertcat(latch.X) - origin, 2, 1)];
fem.grid.tile    = [repelem((1:N)', nnT, 1); zeros(2*nLatch, 1)];
fem.quad         = cell2mat(arrayfun(@(t) reshape(gridId(Ql, t), neT, 4), (1:N)', 'UniformOutput', false));
fem.latch.tiles  = [tA, tB];
fem.latch.xyz    = vertcat(latch.X) - origin;
fem.latch.grids  = [[latch.gA]', [latch.gB]'];
fem.latch.K      = K_latch;  fem.latch.mass = m_latch;
fem.sandwich     = struct('t_skin', t_skin, 'E_skin', E_skin, 'nu_skin', nu_skin, 'rho_skin', rho_skin, ...
                          't_core', t_core, 'rho_core', rho_core, 'G_core', G_core, 'nsm', nsm);
fem.budget       = budget;
save(fullfile(femDir, [jobName '_model.mat']), '-struct', 'fem');
fprintf('Model map saved in %s_model.mat\n', jobName);


%% 10. FIGURE OF THE MODEL
if ~exist(figDir, 'dir'), mkdir(figDir); end
f = figure('Color', 'w', 'Units', 'pixels', 'Position', [40 40 1700 850]);
tl = tiledlayout(f, 1, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, sprintf(['FEM of the reflector: %d tiles, %d CQUAD4, %d latches (1 per shared edge), ' ...
      'clamped at P = grid %d'], N, neT*N, nLatch, P_gp), 'FontWeight', 'bold');
cG1 = [44 95 45]/255; cG3 = [201 216 182]/255; cOr = [180 83 9]/255; cRed = [185 28 28]/255; cTx = [26 26 26]/255;
Lx = vertcat(latch.X) - origin;

% (a) front view with the tile = grid numbers
ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); box(ax, 'on');
Vt = hex_vertices(s, rot);
for t = 1:N
    Pc = to_surface(Cuv(t, :) + Vt, G) - origin;
    patch(ax, Pc(:,1), Pc(:,2), cG3, 'EdgeColor', cG1, 'LineWidth', 0.8);
    text(ax, fem.tile.centre(t,1), fem.tile.centre(t,2), sprintf('%d', t), 'HorizontalAlignment', 'center', ...
         'FontSize', 8, 'Color', cTx);
end
Pc = to_surface(Cuv(1, :) + Vt, G) - origin;
patch(ax, Pc(:,1), Pc(:,2), cRed, 'FaceAlpha', 0.35, 'EdgeColor', cRed, 'LineWidth', 1.5);
hLat = plot(ax, Lx(:,1), Lx(:,2), 's', 'MarkerSize', 4, 'MarkerFaceColor', cOr, 'MarkerEdgeColor', 'none');
hP = plot(ax, 0, 0, 'p', 'MarkerSize', 16, 'MarkerFaceColor', cRed, 'MarkerEdgeColor', 'k');
hAx = plot(ax, -origin(1), -origin(2), 'o', 'MarkerSize', 7, 'MarkerFaceColor', cTx, 'MarkerEdgeColor', 'k');
xlabel(ax, 'x_{FEM} [m]'); ylabel(ax, 'y_{FEM} [m]');
legend(ax, [hP, hLat, hAx], {sprintf('parent node P (grid %d, tile 1)', P_gp), ...
       sprintf('latches (%d)', nLatch), 'paraboloid axis (focus behind it)'}, 'Location', 'northoutside', ...
       'NumColumns', 3);
title(ax, {'(a) Front view. Number = tile = grid of its centre node', ...
           sprintf('children C = grids %d ... %d', C_gp(1), C_gp(end))});

% (b) the mesh in 3-D (plot axes: x, z, y so that y is vertical)
ax = nexttile(tl); hold(ax, 'on'); axis(ax, 'equal'); grid(ax, 'on'); box(ax, 'on');
Vall = reshape(permute(Xf, [1 3 2]), [], 3);
Fall = cell2mat(arrayfun(@(t) Ql + (t-1)*nnT, (1:N)', 'UniformOutput', false));
patch(ax, 'Faces', Fall, 'Vertices', Vall(:, [1 3 2]), 'FaceColor', cG3, 'EdgeColor', cG1, ...
      'EdgeAlpha', 0.35, 'LineWidth', 0.3);
plot3(ax, Lx(:,1), Lx(:,3), Lx(:,2), 's', 'MarkerSize', 3, 'MarkerFaceColor', cOr, 'MarkerEdgeColor', 'none');
plot3(ax, fem.tile.centre(2:end,1), fem.tile.centre(2:end,3), fem.tile.centre(2:end,2), '.', ...
      'Color', cTx, 'MarkerSize', 9);
plot3(ax, 0, 0, 0, 'p', 'MarkerSize', 16, 'MarkerFaceColor', cRed, 'MarkerEdgeColor', 'k');
ff = fem.focus_fem;
plot3(ax, ff(1), ff(3), ff(2), 'o', 'MarkerSize', 8, 'MarkerFaceColor', cOr, 'MarkerEdgeColor', 'k');
text(ax, ff(1), ff(3) + 0.8, ff(2) - 1.5, 'focus', 'Color', cOr, 'FontWeight', 'bold');
xlabel(ax, 'x_{FEM} [m]'); ylabel(ax, 'z_{FEM} (axis) [m]'); zlabel(ax, 'y_{FEM} [m]');
view(ax, 205, 18);
title(ax, {'(b) Shell mesh, latches (orange), child nodes (dots), parent node (star)', ...
           sprintf('%d grids, element size %.2f m, total mass %.0f kg', nGrid, hEl, budget.mass)});
exportgraphics(f, fullfile(figDir, '20_fem_model.png'), 'Resolution', 200);


%% 11. RUN MSC NASTRAN
% The job is launched from the deck folder through cmd.exe (not PowerShell).
% scr=yes: no database kept; old=no: overwrite previous results.
% The licence comes from the network server (27000@licensec7): the PC must
% be on the ISAE network or VPN, otherwise the job stops with
% "USER FATAL MESSAGE 3060 - AUTHORIZATION ERROR".
if runNastran
    fprintf('\n==================== 11. NASTRAN ====================\n');
    old = {'.f06', '.f04', '.log', '.xdb'};
    for i = 1:numel(old)
        fo = fullfile(femDir, [jobName old{i}]);
        if isfile(fo), delete(fo); end
    end
    % A batch file is written next to the deck and executed: it can also be
    % double-clicked to run the job by hand.
    batFile = fullfile(femDir, ['run_' jobName '.bat']);
    fb = fopen(batFile, 'w');
    fprintf(fb, '@echo off\r\nrem Runs MSC Nastran on %s.bdf (written by antenna_fem.m)\r\n', jobName);
    fprintf(fb, 'cd /d "%%~dp0"\r\n');
    if ~isempty(nastranShim) && isfile(nastranShim)
        fprintf(fb, 'rem the launcher needs the wmic shim on recent Windows builds\r\n');
        fprintf(fb, 'set "COMSPEC=%s"\r\n', nastranShim);
    end
    fprintf(fb, '"%s" %s.bdf scr=yes old=no memory=%s\r\n', nastranExe, jobName, nastranMem);
    fclose(fb);
    cmd = ['"' batFile '"'];
    tRun = tic;  [st, txt] = system(cmd);
    f06 = fullfile(femDir, [jobName '.f06']);  logF = fullfile(femDir, [jobName '.log']);
    t0 = tic;                                   % the launcher normally returns when the job is over
    while toc(t0) < 3600
        if isfile(logF) && contains(fileread(logF), 'MSC Nastran finished'), break; end
        if ~isfile(logF) && toc(t0) > 90, break; end        % the job never started
        pause(3);
    end
    if ~isfile(f06)
        error(['Nastran did not start (no %s.f06). Launcher output:\n%s\n' ...
               'If the output only shows a "wmic" message, the launcher crashed: check nastranShim.'], jobName, txt);
    end
    txt06 = fileread(f06);
    d = dir(f06);
    fprintf('Nastran ran for %.0f s (launcher status %d): %s, %.1f MB\n', toc(tRun), st, d.name, d.bytes/1e6);
    if contains(txt06, 'AUTHORIZATION ERROR')
        error(['Nastran could not get a licence from the server (USER FATAL MESSAGE 3060).\n' ...
               'Connect the PC to the ISAE network / VPN and run this script again.\n' ...
               'The deck %s.bdf is written; only the Nastran solution is missing.'], jobName);
    elseif contains(txt06, 'FATAL')
        k = strfind(txt06, 'FATAL');
        error('FATAL message in %s.f06:\n%s', jobName, txt06(max(1, k(1)-200):min(end, k(1)+600)));
    else
        fprintf('No FATAL message.\n');
    end
end


%% 12. COMPACT f06 FOR SDTlib
% The f06 holds the mode shapes of all the grids (VECTOR=ALL, as asked by the
% SDTlib workshop): ~60 MB, used by antenna_fem_check.m and for the surface
% performance. The SDTlib import (Nastran2SDT_Nport) re-reads the whole
% eigenvector section once per child node: with 90 children and the full
% file it takes ~25 min, at every compilation of the Simulink model.
% SDTlib only needs, from the eigenvectors, the rows of P and of the C nodes.
% The compact copy <jobName>_sdt.f06 is the same file with the other rows,
% and the pages left empty, removed. Verified: the imported data (masses,
% LS, omega, EV_C, DPa0, tauCP) are bit-identical; import time ~20 s.
% In the SDTlib block: .f06 = '<jobName>_sdt', .bdf = '<jobName>'.
f06 = fullfile(femDir, [jobName '.f06']);
if isfile(f06)
    fprintf('\n==================== 12. COMPACT f06 FOR SDTlib ====================\n');
    tC = tic;
    nSdt = write_compact_f06(f06, fullfile(femDir, [jobName '_sdt.f06']), [P_gp; C_gp]);
    d = dir(fullfile(femDir, [jobName '_sdt.f06']));
    fprintf('%s: %.2f MB, eigenvectors of %d grids (P and C), written in %.0f s\n', ...
            d.name, d.bytes/1e6, nSdt, toc(tC));
    fprintf('Next: antenna_fem_check.m (sanity checks), antenna_sdt_test.m (SDTlib).\n');
end


%% ========================================================================
%  LOCAL FUNCTIONS
%  ========================================================================

% ------------------------------------------------------------ geometry
% (identical to antenna_tiling.m)

function G = tiling_frame(yc, F)
% Tiling plane tangent to the paraboloid at P0 = (0, yc, yc^2/4F).
G.F  = F;  G.yc = yc;
G.P0 = [0, yc, yc^2/(4*F)];
n    = [0, -yc/(2*F), 1];  G.n = n/norm(n);
G.e1 = [1 0 0];
e2   = cross(G.n, G.e1);   G.e2 = e2/norm(e2);
end


function P = to_surface(uv, G)
% Tiling-plane coordinates (u, v) -> paraboloid, along the plane normal.
Q = G.P0 + uv(:,1)*G.e1 + uv(:,2)*G.e2;
n = G.n; F = G.F;
A = (n(1)^2 + n(2)^2)/(4*F);
B = 2*(Q(:,1)*n(1) + Q(:,2)*n(2))/(4*F) - n(3);
C = (Q(:,1).^2 + Q(:,2).^2)/(4*F) - Q(:,3);
sq = sqrt(B.^2 - 4*A*C);
t1 = (-B + sq)/(2*A);  t2 = (-B - sq)/(2*A);
t = t1;  i = abs(t2) < abs(t1);  t(i) = t2(i);
P = Q + t*n;
end


function n = surf_normal(P, F)
% Unit normal of the paraboloid at P, towards the focus side.
n = [-P(:,1)/(2*F), -P(:,2)/(2*F), ones(size(P,1), 1)];
n = n./vecnorm(n, 2, 2);
end


function C = hex_centres(pitch, k, rot)
% Centres of a hexagonal patch with k rings (rot: 'vertex-down' layout).
[I, J] = meshgrid(-k:k);
keep = abs(I + J) <= k;
I = I(keep); J = J(keep);
C = pitch*[I + J/2, J*sqrt(3)/2];
if rot, C = C(:, [2 1]); end
end


function V = hex_vertices(s, rot)
% Regular hexagon, flat-to-flat s, counter-clockwise (rot: flat-top).
a = s/sqrt(3);
ang = ((30:60:330)' - 30*rot)*pi/180;
V = a*[cos(ang), sin(ang)];
end


function [Aproj, ymin] = aperture_eval(s, yc, k, F, gap, nEdge, rot)
% Projected area of the tiles and lowest point of the aperture.
G = tiling_frame(yc, F);
C = hex_centres(s + gap, k, rot);
V = hex_vertices(s, rot);
B = zeros(6*nEdge, 2); f = (0:nEdge-1)'/nEdge;
for e = 1:6
    B((e-1)*nEdge + (1:nEdge), :) = V(e,:) + f*(V(mod(e,6)+1,:) - V(e,:));
end
nb = size(B, 1); N = size(C, 1);
P  = to_surface([reshape(B(:,1) + C(:,1)', [], 1), reshape(B(:,2) + C(:,2)', [], 1)], G);
X  = reshape(P(:,1), nb, N);  Y = reshape(P(:,2), nb, N);
Aproj = sum(polyarea(X, Y));  ymin = min(Y(:));
end


function D = aperture_Deq(s, yc, k, F, gap, nEdge, rot)
A = aperture_eval(s, yc, k, F, gap, nEdge, rot);
D = sqrt(4*A/pi);
end


function yc = clearance_yc(s, k, F, gap, h_c, nEdge, opts, rot)
% Tiling centre that puts the lowest point of the aperture at h_c.
res = @(yc) lowest(s, yc, k, F, gap, nEdge, rot) - h_c;
yc  = fzero(res, [h_c, h_c + 2*(k + 1)*(s + gap) + 10], opts);
end


function y = lowest(s, yc, k, F, gap, nEdge, rot)
[~, y] = aperture_eval(s, yc, k, F, gap, nEdge, rot);
end

% ------------------------------------------------------------ mesh

function [P, Q] = hex_quad_mesh(s, n, rot)
% All-quad mesh of the hexagon: 3 rhombi (centre, V_e, V_e+1, V_e+2), each
% with n x n CQUAD4, nodes numbered counter-clockwise (normal = +reflector
% normal). The node set is the regular triangular lattice of spacing a/n.
V = hex_vertices(s, rot);
P = zeros(0, 2); Q = zeros(0, 4);
for e = [1 3 5]
    A = V(e, :);  B = V(mod(e + 1, 6) + 1, :);
    idx = zeros(n + 1);
    for i = 0:n
        for j = 0:n
            P(end+1, :) = (i/n)*A + (j/n)*B;                               %#ok<AGROW>
            idx(i+1, j+1) = size(P, 1);
        end
    end
    for i = 0:n-1
        for j = 0:n-1
            Q(end+1, :) = [idx(i+1, j+1), idx(i+2, j+1), idx(i+2, j+2), idx(i+1, j+2)];  %#ok<AGROW>
        end
    end
end
[P, ~, map] = uniquetol(P, 1e-9, 'ByRows', true, 'DataScale', 1);   % merge the rhombus seams
Q = map(Q);
end


function nKept = write_compact_f06(f06In, f06Out, keepGrids)
% Copy of an f06 without the eigenvector rows of the grids not in keepGrids
% and without the eigenvector pages that become empty. Everything else
% (GPWG, eigenvalues, effective mass, participation factors) is untouched.
L   = readlines(f06In);
tok = regexp(L, '^\s+(\d+)\s+G\s+[-+\d.E ]+$', 'tokens', 'once');   % "  1001  G  t1 ... r3"
isEV = ~cellfun(@isempty, tok);
gid  = zeros(size(L));
gid(isEV) = cellfun(@(c) str2double(c{1}), tok(isEV));
keep = ~(isEV & ~ismember(gid, keepGrids));
pageId = cumsum(startsWith(L, '1'));                               % '1' in column 1 = new page
evPage = unique(pageId(contains(L, 'R E A L   E I G E N V E C T O R   N O .')));
hasKept = accumarray(pageId + 1, isEV & keep, [max(pageId) + 1, 1]) > 0;
dropPage = ismember(pageId, evPage) & ~hasKept(pageId + 1);
writelines(L(keep & ~dropPage), f06Out);
nKept = numel(unique(gid(isEV & keep)));
end


function idx = local_index(Pl, xy)
% Local node numbers of the points xy (they must coincide with mesh nodes).
idx = zeros(size(xy, 1), 1);
for i = 1:size(xy, 1)
    [dmin, idx(i)] = min(sum((Pl - xy(i, :)).^2, 2));
    assert(dmin < 1e-12, 'Point not found in the tile mesh.');
end
end


function I = point_inertia(m, x)
% Inertia tensor of point masses m at positions x, about the origin.
r2 = sum(x.^2, 2);
I = zeros(3);
for i = 1:3
    for j = 1:3
        I(i, j) = sum(m.*((i == j)*r2 - x(:,i).*x(:,j)));
    end
end
end

% ------------------------------------------------------------ Nastran small field format

function s = fI(n)
% Integer in an 8-character field.
s = sprintf('%8d', n);
end


function s = fS(str)
% Character entry in an 8-character field.
s = sprintf('%8s', str);
end


function s = fB
% Blank 8-character field.
s = '        ';
end


function s = fR(x)
% Real number in an 8-character field with the highest precision that fits
% (Nastran forms such as 6.5+10, .0006, -12.3457, 1.-5).
if abs(x) < 1e-9, s = '      0.'; return; end
for p = 7:-1:1
    t = sprintf('%.*g', p, x);
    k = find(t == 'e', 1);
    if isempty(k)
        man = t; ex = '';
    else
        man = t(1:k-1); ex = sprintf('%+d', str2double(t(k+1:end)));
    end
    if ~any(man == '.'), man = [man '.']; end                              %#ok<AGROW>
    if strncmp(man, '0.', 2), man = man(2:end); elseif strncmp(man, '-0.', 3), man = ['-' man(3:end)]; end
    t = [man ex];
    if numel(t) <= 8, break; end
end
s = sprintf('%8s', t);
end


function write_rbe2(fid, eid, gn, gm)
% RBE2 with all 6 DOF, any number of dependent grids (5 on the first line,
% 8 on each continuation line).
fprintf(fid, 'RBE2    %8d%8d%8d', eid, gn, 123456);
n1 = min(5, numel(gm));
fprintf(fid, '%8d', gm(1:n1));  fprintf(fid, '\n');
gm = gm(n1+1:end);
while ~isempty(gm)
    n1 = min(8, numel(gm));
    fprintf(fid, '        ');  fprintf(fid, '%8d', gm(1:n1));  fprintf(fid, '\n');
    gm = gm(n1+1:end);
end
end
