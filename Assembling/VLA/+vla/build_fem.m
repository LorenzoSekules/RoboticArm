function fem = build_fem(geo, p)
%VLA.BUILD_FEM  Finite element model of the tiled reflector (no file written).
%
%   fem = vla.build_fem(geo, p)
%
%   geo : geometry from antenna_1_geometry.m (data/antenna_geometry.mat)
%   p   : parameters (antenna_params.m)
%   fem : everything needed to write the Nastran deck and to use the
%         results (node map, latches, parent / child nodes, mass budget).
%
% MODEL
%   * Tiles: curved shells, CQUAD4 + PCOMP (CFRP skin / Al honeycomb / CFRP
%     skin). Each tile is meshed with the same regular quad mesh (3 rhombi,
%     nSub elements per side) projected on the paraboloid.
%   * Reference surface (p.fem.nodeSurface):
%       'face' : the shell nodes lie ON the paraboloid, i.e. on the reflecting
%                face of the front skin; the laminate is behind them (PCOMP
%                Z0 = -t_tot). Node coordinates = nominal reflecting surface.
%       'mid'  : nodes on the mid-surface of the sandwich (t_tot/2 behind).
%   * Latches: ONE per shared edge, at mid-edge, across the gap. Two
%     coincident nodes (one per tile) joined by a 6-DOF CBUSH in a local
%     frame (x across the gap, y along the edge, z normal), each tied by an
%     RBE2 to the edge nodes of its tile within bracketHalfWidth of mid-edge;
%     half the latch mass (CONM2) on each node. Latch level (p.fem.latchLevel):
%       'mid'  : latch nodes at mid-thickness -> the latch loads act in the
%                mid-plane of the sandwich, as in the real joint (no extra
%                moment); with nodeSurface 'face' the RBE2 arms include the
%                t_tot/2 offset from the face nodes to the mid-plane.
%       'face' : latch nodes on the reflecting face (eccentric: only for
%                the verification study).
%   * Parent node P = centre node of the lowest tile (grid 1); an RBE2 makes
%     the nodes within fittingRadius rigid with it (the boom fitting).
%     Bracket and fitting sizes are rounded to a whole number of element
%     sizes: with nSub = 6, 12, 18 they are exactly the same physical size.
%     Child nodes C = centre nodes of the other tiles (grid = tile number).
%   * FEM frame = paraboloid frame translated to P (axes parallel).
%
% NUMBERING (S = 1000 while a tile has < 1000 nodes and elements, B = 100000;
% both grow by x10 for finer meshes so that the numbers never overlap)
%   tile t = 1..N (1 = lowest, then bottom to top, left to right)
%   grid t = centre node of tile t; grid S t + i = other nodes of tile t
%   grid 9B + 2e-1 / 2e = the two nodes of latch e
%   CQUAD4 S t + q, CBUSH 5B + e, RBE2 6B + ..., 7B + 1 (fitting),
%   CONM2 8B + ..., CORD2R e (frame of latch e)

L    = geo.L;
F    = L.F;  s = L.s;  rot = L.rot;  G = L.G;  pitch = L.pitch;  N = L.N;
nSub = p.mesh.nSub;
tTot = p.tile.t_tot;
a    = s/sqrt(3);
hEl  = a/nSub;                                        % element size along the tile side
nFoot = max(1, round(p.latch.bracketHalfWidth/hEl));  % edge nodes tied to a latch on each side
assert(nFoot <= nSub/2 - 1, 'Latch bracket too wide for this mesh (reduce bracketHalfWidth).');
nRing = max(1, round(p.interface.fittingRadius/hEl));  % rings of nodes rigid with P
rFit  = nRing*hEl;                                     % actual fitting radius
assert(rFit < s/2 - hEl, 'Fitting radius too large for the tile.');

%% tiles: numbering (bottom to top) and shared edges
Cuv = L.centres;
Cs  = vla.to_surface(Cuv, G);
[~, order] = sortrows(round([Cs(:,2), Cs(:,1)], 6));
Cuv = Cuv(order, :);  Cs = Cs(order, :);  ring = L.ring(order);
if rot
    assert(abs(Cs(1,1)) < 1e-9 && Cs(1,2) < Cs(2,2) - 1e-6, 'The lowest tile must be unique and on x = 0.');
end
Dc = sqrt((Cuv(:,1) - Cuv(:,1)').^2 + (Cuv(:,2) - Cuv(:,2)').^2);
[tA, tB] = find(triu(abs(Dc - pitch) < 1e-6*pitch));
nLatch = numel(tA);
assert(nLatch == L.nEdges, 'Unexpected number of shared edges.');
adj = sparse([tA; tB], [tB; tA], 1, N, N);           % every tile must reach tile 1 through latches
reach = false(N, 1);  reach(1) = true;  front = 1;
while ~isempty(front)
    nb = find(any(adj(front, :), 1)' & ~reach);  reach(nb) = true;  front = nb;
end
assert(all(reach), 'Some tiles are not connected to the parent tile.');

%% mesh of the tiles
[Pl, Ql] = vla.hex_quad_mesh(s, nSub, rot);
nnT = size(Pl, 1);  neT = size(Ql, 1);
[~, iCen] = min(sum(Pl.^2, 2));
locId = zeros(nnT, 1);  locId(setdiff(1:nnT, iCen)) = 1:nnT-1;
S  = 10^max(3, ceil(log10(max(nnT, neT) + 1)));     % id stride per tile (1000 for nSub <= 16)
Bb = 10^ceil(log10(S*(N + 1) + 1));                  % id base of latches and connectors
gridId = zeros(nnT, N);
Xs = zeros(nnT, 3, N);                               % points of the paraboloid (reflecting face)
for t = 1:N
    gridId(:, t) = S*t + locId;  gridId(iCen, t) = t;
    Xs(:, :, t)  = vla.to_surface(Cuv(t, :) + Pl, G);
end
Xn = Xs;                                             % node positions
if strcmp(p.fem.nodeSurface, 'mid')
    for t = 1:N, Xn(:, :, t) = Xs(:, :, t) - (tTot/2)*vla.surf_normal(Xs(:, :, t), F); end
    Z0 = [];                                         % default: laminate centred on the nodes
else
    Z0 = -tTot;                                      % laminate from the nodes backwards
end
% element normals must point to the reflecting side (so that Z0 < 0 is "behind")
for t = 1:N
    X = Xn(:, :, t);
    nq = cross(X(Ql(:,3), :) - X(Ql(:,1), :), X(Ql(:,4), :) - X(Ql(:,2), :), 2);
    cq = (X(Ql(:,1), :) + X(Ql(:,2), :) + X(Ql(:,3), :) + X(Ql(:,4), :))/4;
    assert(all(sum(nq.*vla.surf_normal(cq, F), 2) > 0), 'Element normal not towards the focus.');
end

%% latches
latch = struct('tA', num2cell(tA), 'tB', num2cell(tB), 'gA', [], 'gB', [], 'footA', [], ...
               'footB', [], 'Xp', [], 'ex', [], 'ey', [], 'ez', [], 'gapSurf', []);
q = (-nFoot:nFoot)';
for e = 1:nLatch
    d  = (Cuv(tB(e), :) - Cuv(tA(e), :))/pitch;    % across the gap, in the tiling plane
    ed = [-d(2), d(1)];                             % along the edge
    iA = local_index(Pl,  (s/2)*d + q*hEl*ed);
    iB = local_index(Pl, -(s/2)*d + q*hEl*ed);
    Xa = Xs(iA(nFoot + 1), :, tA(e));  Xb = Xs(iB(nFoot + 1), :, tB(e));
    Xm = (Xa + Xb)/2;                               % mid-gap, on the reflecting face
    ex = (Xb - Xa)/norm(Xb - Xa);
    nz = vla.surf_normal(Xm, F);
    ez = nz - (nz*ex')*ex;  ez = ez/norm(ez);
    ey = cross(ez, ex);
    if strcmp(p.fem.latchLevel, 'mid'), Xl = Xm - (tTot/2)*ez; else, Xl = Xm; end
    latch(e).gA = 9*Bb + 2*e - 1;  latch(e).gB = 9*Bb + 2*e;
    latch(e).footA = gridId(iA, tA(e))';  latch(e).footB = gridId(iB, tB(e))';
    latch(e).Xp = Xl;  latch(e).ex = ex;  latch(e).ey = ey;  latch(e).ez = ez;
    latch(e).gapSurf = norm(Xb - Xa);
end

%% parent node and fitting
P_gp = 1;  C_gp = (2:N)';
rLoc = sqrt(sum((Pl - Pl(iCen, :)).^2, 2));
hubDep = gridId(rLoc > 1e-9 & rLoc <= rFit*(1 + 1e-6), 1)';
origin = Xn(iCen, :, 1);                            % P in the paraboloid frame = FEM origin

%% FEM frame and mass budget (independent check of the Nastran GPWG)
Xf = Xn - origin;
mEl = zeros(neT, N);  cEl = zeros(neT, 3, N);  cMid = zeros(neT, 3, N);
for t = 1:N
    X1 = Xf(Ql(:,1), :, t); X2 = Xf(Ql(:,2), :, t); X3 = Xf(Ql(:,3), :, t); X4 = Xf(Ql(:,4), :, t);
    A1 = 0.5*vecnorm(cross(X2 - X1, X3 - X1, 2), 2, 2);
    A2 = 0.5*vecnorm(cross(X3 - X1, X4 - X1, 2), 2, 2);
    mEl(:, t) = p.tile.arealMass*(A1 + A2);
    cEl(:, :, t) = (A1.*(X1 + X2 + X3)/3 + A2.*(X1 + X3 + X4)/3)./(A1 + A2);
    nC = vla.surf_normal(cEl(:, :, t) + origin, F);
    if strcmp(p.fem.nodeSurface, 'face'), cMid(:, :, t) = cEl(:, :, t) - (tTot/2)*nC;
    else, cMid(:, :, t) = cEl(:, :, t); end
end
xLatch = vertcat(latch.Xp) - origin;
mPts = [mEl(:); p.latch.mass*ones(nLatch, 1)];
budget = mass_props(mPts, [reshape(permute(cMid, [1 3 2]), [], 3); xLatch]);     % true mass position
budgetNodes = mass_props(mPts, [reshape(permute(cEl, [1 3 2]), [], 3); xLatch]); % mass on the nodes
budget.area = sum(mEl(:))/p.tile.arealMass;
budget.mTiles = sum(mEl(:));  budget.mLatches = nLatch*p.latch.mass;

%% output struct
fem.jobName = p.analysis.jobName;
fem.P_gp = P_gp;  fem.C_gp = C_gp;  fem.N = N;  fem.nLatch = nLatch;
fem.nnT = nnT;  fem.neT = neT;  fem.Pl = Pl;  fem.Ql = Ql;  fem.iCen = iCen;
fem.gridId = gridId;  fem.Xf = Xf;  fem.Z0 = Z0;  fem.idStride = S;  fem.idBase = Bb;
fem.latch = latch;  fem.hubDep = hubDep;
fem.origin_in_paraboloid = origin;                 % X_paraboloid = X_fem + origin
fem.focus_fem = [0 0 F] - origin;
fem.F = F;
fem.tile.id     = (1:N)';
fem.tile.centre = squeeze(Xf(iCen, :, :))';        % node at the tile centre, FEM frame
fem.tile.normal = vla.surf_normal(squeeze(Xs(iCen, :, :))', F);
fem.tile.uv     = Cuv;  fem.tile.ring = ring;
fem.grid.id   = [gridId(:); reshape([[latch.gA]; [latch.gB]], [], 1)];
fem.grid.xyz  = [reshape(permute(Xf, [1 3 2]), [], 3); repelem(xLatch, 2, 1)];
fem.grid.tile = [repelem((1:N)', nnT, 1); zeros(2*nLatch, 1)];
fem.quad      = cell2mat(arrayfun(@(t) reshape(gridId(Ql, t), neT, 4), (1:N)', 'UniformOutput', false));
fem.latch_tiles = [tA, tB];
fem.latch_xyz   = xLatch;
fem.budget      = budget;  fem.budgetNodes = budgetNodes;
fem.mesh = struct('nSub', nSub, 'hEl', hEl, 'nFoot', nFoot, 'bracketHalfWidth', nFoot*hEl, ...
                  'fittingRadius', rFit, 'nGrid', nnT*N + 2*nLatch, 'nQuad', neT*N);
fem.gapOnSurface = [min([latch.gapSurf]), max([latch.gapSurf])];
fem.params = struct('tile', p.tile, 'latch', p.latch, 'mesh', p.mesh, 'interface', p.interface, ...
                    'fem', p.fem, 'analysis', p.analysis);
fem.geometry = struct('D_eq', p.optics.D_eq, 'F', F, 'h_c', p.optics.h_c, 'k', L.k, 's', s, ...
                      'yc', L.yc, 'gap', L.gap, 'orientation', p.tiling.orientation);
end


function idx = local_index(Pl, xy)
% Local node numbers of the points xy (they must coincide with mesh nodes).
idx = zeros(size(xy, 1), 1);
for i = 1:size(xy, 1)
    [dmin, idx(i)] = min(sum((Pl - xy(i, :)).^2, 2));
    assert(dmin < 1e-12, 'Latch point not found in the tile mesh.');
end
end


function B = mass_props(m, x)
% Mass, centre of gravity and inertia tensors (about the origin and the CG).
B.mass = sum(m);
B.cg   = sum(m.*x, 1)/B.mass;
B.I_P  = inertia(m, x);
B.I_cg = inertia(m, x - B.cg);
end


function I = inertia(m, x)
r2 = sum(x.^2, 2);
I = zeros(3);
for i = 1:3
    for j = 1:3
        I(i, j) = sum(m.*((i == j)*r2 - x(:, i).*x(:, j)));
    end
end
end
