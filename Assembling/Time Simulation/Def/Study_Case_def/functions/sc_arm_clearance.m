function c = sc_arm_clearance(Q, robot, koz)
% SC_ARM_CLEARANCE  Signed clearance of the arm links from a spherical
% keep-out zone: min distance of the link segments from koz.center minus
% koz.radius (negative = the arm is inside the KOZ).
%   Q: 7xN joint configurations, c: 1xN [m].
c = zeros(1,size(Q,2));
for i = 1:size(Q,2)
    [~,P] = sc_fk(Q(:,i), robot);
    d = inf;
    for s = 1:size(P,2)-1
        d = min(d, segDist(koz.center, P(:,s), P(:,s+1)));
    end
    c(i) = d - koz.radius;
end
end


function d = segDist(p, a, b)
ab = b - a; L2 = ab.'*ab;
if L2 < 1e-12, d = norm(p - a); return; end
t = min(max((p - a).'*ab / L2, 0), 1);
d = norm(p - (a + t*ab));
end
