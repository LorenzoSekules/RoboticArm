function [P, Q] = hex_quad_mesh(s, n, rot)
%VLA.HEX_QUAD_MESH  All-quadrilateral mesh of one hexagonal tile.
%
%   [P, Q] = vla.hex_quad_mesh(s, n, rot)
%
%   The hexagon is split into 3 rhombi (centre + three consecutive corners),
%   each meshed with n x n quadrilaterals. The nodes form a regular
%   triangular lattice of spacing a/n (a = side), so:
%     * every edge has n+1 nodes; with n even, one node sits at mid-edge
%       (where the latch is attached);
%     * plain averages over the nodes are area averages.
%   P : [nNodes x 2] nodes in the tile frame (centre at the origin)
%   Q : [3n^2 x 4] quadrilaterals, counter-clockwise (element normal = +n
%       of the tiling plane, i.e. towards the focus once projected)

V = vla.hex_vertices(s, rot);
P = zeros(0, 2);  Q = zeros(0, 4);
for e = [1 3 5]
    A = V(e, :);  B = V(mod(e + 1, 6) + 1, :);
    idx = zeros(n + 1);
    for i = 0:n
        for j = 0:n
            P(end+1, :) = (i/n)*A + (j/n)*B;                                %#ok<AGROW>
            idx(i+1, j+1) = size(P, 1);
        end
    end
    for i = 0:n-1
        for j = 0:n-1
            Q(end+1, :) = [idx(i+1, j+1), idx(i+2, j+1), idx(i+2, j+2), idx(i+1, j+2)];   %#ok<AGROW>
        end
    end
end
[P, ~, map] = uniquetol(P, 1e-9, 'ByRows', true, 'DataScale', 1);    % merge the rhombus seams
Q = map(Q);
end
