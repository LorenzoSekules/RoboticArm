function G = tiling_frame(yc, F)
%VLA.TILING_FRAME  Plane tangent to the paraboloid where the tiles are laid out.
%
%   G = vla.tiling_frame(yc, F)
%
%   Parent paraboloid z = (x^2 + y^2)/(4F), vertex at the origin, axis +z.
%   The tiling plane touches it at P0 = (0, yc, yc^2/4F):
%     G.P0    tangency point (centre of the central tile)
%     G.n     unit normal, towards the focus side
%     G.e1    in-plane axis along x
%     G.e2    in-plane axis up the slope (towards +y)
%     G.beta  tilt of the plane w.r.t. the aperture plane z = 0 [deg]
%     G.F, G.yc  inputs

G.F    = F;
G.yc   = yc;
G.P0   = [0, yc, yc^2/(4*F)];
n      = [0, -yc/(2*F), 1];
G.n    = n/norm(n);
G.e1   = [1 0 0];
e2     = cross(G.n, G.e1);
G.e2   = e2/norm(e2);
G.beta = atand(yc/(2*F));
end
