function n = surf_normal(P, F)
%VLA.SURF_NORMAL  Unit normal of the paraboloid z = (x^2+y^2)/4F at the points P.
%
%   n = vla.surf_normal(P, F)      P: [n x 3], n: [n x 3]
%
%   The normal points to the reflecting side (towards the focus). Only x
%   and y of P are used, so P may also lie slightly off the surface.

n = [-P(:,1)/(2*F), -P(:,2)/(2*F), ones(size(P, 1), 1)];
n = n./vecnorm(n, 2, 2);
end
