function L = analyse_layout(s, yc, k, F, gap, rot, nGeo)
%VLA.ANALYSE_LAYOUT  Geometry of a converged tiling layout, tile by tile.
%
%   L = vla.analyse_layout(s, yc, k, F, gap, rot, nGeo)
%
%   Every tile is the exact patch of the paraboloid bounded by the
%   projection of its planar hexagon (curved tile). For each tile:
%   projected area and centroid, true curved area, largest 3-D corner chord
%   (stowage), shell depth from the plane of its corners (mold depth), RMS
%   distance from the best flat plate (why the tiles must be curved), and
%   principal radii of curvature at the centre. nGeo = mesh subdivisions
%   used for these integrals (independent of the FEM mesh).
%
%   Main fields of L (lengths in m, the paraboloid frame of the header of
%   antenna_1_geometry.m):
%     s, a, cc, pitch, gap, k, N, yc, F, rot, G   layout data
%     centres [N x 2], ring, centreTile, lowestTile
%     outline{t}, corners{t}, mesh{t} [nodes x 3], meshQuad (local quads)
%     Aproj, Deq, cxAp, cyAp, Asurf, xExt, yExt, zExt, rMax
%     chord, depth, Rmer, Rhoop, flatRMS, flatRMS_refl  (per tile)
%     nEdges = shared edges = latches (one latch per shared edge)

G = vla.tiling_frame(yc, F);
L.s = s;  L.k = k;  L.yc = yc;  L.F = F;  L.gap = gap;  L.rot = rot;  L.G = G;
L.pitch = s + gap;
L.a     = s/sqrt(3);
L.cc    = 2*L.a;
L.Ahex  = sqrt(3)/2*s^2;
[C, ring] = vla.hex_centres(L.pitch, k, rot);
N = size(C, 1);
L.N = N;  L.centres = C;  L.ring = ring;
L.centreTile = find(ring == 0);
L.nEdges  = 9*k^2 + 3*k;                     % shared edges = latches
wRow = 2*k*L.pitch + s;                      % patch size along the rows of tiles
wAcr = sqrt(3)*k*L.pitch + 2*L.a;            % patch size across the rows
if rot, L.width_u = wAcr; L.width_v = wRow; else, L.width_u = wRow; L.width_v = wAcr; end
L.nShapes = nnz(C(:,1) > 1e-9) + nnz(abs(C(:,1)) <= 1e-9);   % mirror pairs about x = 0

B = vla.hex_boundary(s, 12, rot);
V = vla.hex_vertices(s, rot);
[Mp, Mq] = vla.hex_quad_mesh(s, nGeo, rot);
L.meshQuad = Mq;
[L.outline, L.corners, L.mesh] = deal(cell(N, 1));
[Ap, cx, cy, As, chord, rmsF, depth, Rm, Rh] = deal(zeros(N, 1));
L.planeMu = zeros(N, 3);  L.planeN = zeros(N, 3);  L.centreSurf = zeros(N, 3);
for t = 1:N
    P  = vla.to_surface(C(t, :) + B,  G);     % curved outline
    Pv = vla.to_surface(C(t, :) + V,  G);     % six corners
    Pm = vla.to_surface(C(t, :) + Mp, G);     % nodes of the curved shell
    Pc = vla.to_surface(C(t, :), G);          % tile centre on the surface
    L.outline{t} = P;  L.corners{t} = Pv;  L.mesh{t} = Pm;  L.centreSurf(t, :) = Pc;

    % projected (front-view) area and centroid: shoelace formula
    xs = P([2:end 1], 1);  ys = P([2:end 1], 2);
    cr = P(:,1).*ys - xs.*P(:,2);
    A2 = sum(cr)/2;
    cx(t) = sum((P(:,1) + xs).*cr)/(6*A2);  cy(t) = sum((P(:,2) + ys).*cr)/(6*A2);
    Ap(t) = abs(A2);

    % true area of the curved shell (each quad = 2 triangles)
    X1 = Pm(Mq(:,1), :); X2 = Pm(Mq(:,2), :); X3 = Pm(Mq(:,3), :); X4 = Pm(Mq(:,4), :);
    As(t) = 0.5*sum(vecnorm(cross(X2 - X1, X3 - X1, 2), 2, 2) + vecnorm(cross(X3 - X1, X4 - X1, 2), 2, 2));

    % largest 3-D corner-to-corner chord (stowage envelope)
    D2 = sum((permute(Pv, [1 3 2]) - permute(Pv, [3 1 2])).^2, 3);
    chord(t) = sqrt(max(D2(:)));

    % best flat plate (least-squares plane through the patch) and its RMS error
    mu = mean(Pm, 1);
    [~, ~, W] = svd(Pm - mu, 0);
    nb = W(:, 3)';
    if dot(nb, vla.surf_normal(Pc, F)) < 0, nb = -nb; end
    rmsF(t) = sqrt(mean(((Pm - mu)*nb').^2));
    L.planeMu(t, :) = mu;  L.planeN(t, :) = nb;

    % shell depth: peak-to-valley from the plane through the six corners
    mc = mean(Pv, 1);
    [~, ~, Wc] = svd(Pv - mc, 0);
    dc = (Pm - mc)*Wc(:, 3);
    depth(t) = max(dc) - min(dc);

    % principal radii of curvature at the tile centre
    rho   = hypot(Pc(1), Pc(2))/(2*F);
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
% lowest tile (smallest centre height; on x = 0 for the 'vertex-down' layout)
[~, L.lowestTile] = min(L.centreSurf(:,2) + 1e-6*abs(L.centreSurf(:,1)));
end
