function [Aproj, ymin] = aperture_eval(s, yc, k, F, gap, nEdge, rot)
%VLA.APERTURE_EVAL  Front-view metrics of a tiling layout.
%
%   [Aproj, ymin] = vla.aperture_eval(s, yc, k, F, gap, nEdge, rot)
%
%   Projected area of the tiles on the aperture plane z = 0 (gaps excluded:
%   they do not reflect) and lowest y of the aperture (the clearance).
%   Each tile outline is sampled with nEdge points per edge, projected on
%   the paraboloid and then on z = 0. Vectorised over all tiles.

G  = vla.tiling_frame(yc, F);
C  = vla.hex_centres(s + gap, k, rot);
B  = vla.hex_boundary(s, nEdge, rot);
nb = size(B, 1);  N = size(C, 1);
U  = reshape(B(:,1) + C(:,1)', [], 1);
V  = reshape(B(:,2) + C(:,2)', [], 1);
P  = vla.to_surface([U, V], G);
X  = reshape(P(:,1), nb, N);
Y  = reshape(P(:,2), nb, N);
Aproj = sum(polyarea(X, Y));          % polyarea works column by column
ymin  = min(Y(:));
end
