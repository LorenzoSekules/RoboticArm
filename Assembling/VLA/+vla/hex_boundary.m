function B = hex_boundary(s, m, rot)
%VLA.HEX_BOUNDARY  m points per edge along the hexagon outline (counter-clockwise).
%
%   B = vla.hex_boundary(s, m, rot)      B: [6m x 2]

V = vla.hex_vertices(s, rot);
B = zeros(6*m, 2);
f = (0:m-1)'/m;
for e = 1:6
    v1 = V(e, :);  v2 = V(mod(e, 6) + 1, :);
    B((e-1)*m + (1:m), :) = v1 + f*(v2 - v1);
end
end
