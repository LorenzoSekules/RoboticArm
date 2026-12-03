function [C, ring] = hex_centres(pitch, k, rot)
%VLA.HEX_CENTRES  Centres of a hexagonal patch of tiles with k rings.
%
%   [C, ring] = vla.hex_centres(pitch, k, rot)
%
%   pitch : distance between neighbouring centres (tile size + gap) [m]
%   k     : rings around the centre tile -> N = 1 + 3k(k+1) tiles
%   rot   : false = 'flat-bottom' (rows of tiles along x, flat lower edge)
%           true  = 'vertex-down' (one tile at the lowest tip, on x = 0)
%   C     : [N x 2] centres in the tiling plane (u, v)
%   ring  : [N x 1] ring index of each tile (0 = centre tile)

[I, J] = meshgrid(-k:k);
keep = abs(I + J) <= k;
I = I(keep);  J = J(keep);
C = pitch*[I + J/2, J*sqrt(3)/2];
if rot, C = C(:, [2 1]); end
ring = max(abs([I, J, I + J]), [], 2);
end
