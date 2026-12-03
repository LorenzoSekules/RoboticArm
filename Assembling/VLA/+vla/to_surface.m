function P = to_surface(uv, G)
%VLA.TO_SURFACE  Tiling-plane coordinates -> points on the paraboloid.
%
%   P = vla.to_surface(uv, G)
%
%   uv : [n x 2] coordinates (u along G.e1, v along G.e2) in the tiling plane
%   G  : tiling frame from vla.tiling_frame
%   P  : [n x 3] points of the paraboloid z = (x^2+y^2)/4F reached by moving
%        each plane point along the plane normal G.n (P = Q + t n). The
%        quadratic in t has two roots; the one closest to the plane is kept.

Q = G.P0 + uv(:,1)*G.e1 + uv(:,2)*G.e2;
n = G.n;  F = G.F;
A = (n(1)^2 + n(2)^2)/(4*F);
B = 2*(Q(:,1)*n(1) + Q(:,2)*n(2))/(4*F) - n(3);
C = (Q(:,1).^2 + Q(:,2).^2)/(4*F) - Q(:,3);
if abs(A) < 1e-14
    t = -C./B;
else
    sq = sqrt(B.^2 - 4*A*C);
    t1 = (-B + sq)/(2*A);  t2 = (-B - sq)/(2*A);
    t = t1;  i = abs(t2) < abs(t1);  t(i) = t2(i);
end
P = Q + t*n;
end
