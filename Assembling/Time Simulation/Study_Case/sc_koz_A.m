function koz = sc_koz_A(W, qDev, robot, radius)
% SC_KOZ_A  Spherical keep-out zone for scenario A.
%
% Illustrative KOZ (e.g. the clearance envelope of a sensor or appendage)
% that the NOMINAL arm sweeps through during the transport, while the arm
% reconfigured with the self-motion qDev (A = 15 deg) passes beside it.
% The centre is found by a grid search around the nominal elbow at the peak
% of the reconfiguration, maximising min(penetration of the nominal arm,
% clearance of the reconfigured arm), with the whole arm (all link segments)
% over the whole window, and keeping the KOZ away from the end-effector and
% the carried tile (EE path unchanged, so no self-motion could avoid it).
%
% koz fields: center, radius, points (= center, used by sc_ref_A for the
% sign tie-break), penNominal [m], clearDesign [m].

TILE_R = 1.0;                                  % tile circumradius [m]
ii = 1:max(1,round(1/median(diff(W.t)))):numel(W.t);   % ~1 s grid
[An,Bn,En] = sweep(W.q(:,ii), robot);
[Ad,Bd]    = sweep(qDev(:,ii), robot);

[~,iPk] = max(max(abs(qDev - W.q),[],1));
[~,P0]  = sc_fk(W.q(:,iPk), robot);
best = struct('score',-inf);
cg = P0(:,4);
for h = [0.04 0.01]                            % coarse, then fine grid
    g = (-15:15)*h;
    [X,Y,Z] = ndgrid(g,g,g);
    C  = cg + [X(:) Y(:) Z(:)].';
    dn = dsegAll(C,An,Bn); dd = dsegAll(C,Ad,Bd);
    de = min(sqrt(sum((permute(C,[2 3 1]) - permute(En,[3 2 1])).^2,3)),[],2).';
    sc = min(radius - dn, dd - radius);
    sc(de < radius + TILE_R) = -inf;
    [s,ib] = max(sc);
    if s > best.score
        best = struct('score',s,'c',C(:,ib),'pen',radius-dn(ib),'clr',dd(ib)-radius);
    end
    cg = best.c;
end
if best.score <= 0
    warning('sc_koz_A: no KOZ of radius %.2f m separates the nominal and reconfigured arm.', radius);
end
koz.center = best.c;
koz.radius = radius;
koz.points = best.c;
koz.penNominal  = best.pen;
koz.clearDesign = best.clr;
end


function [A,B,E] = sweep(Q, robot)
S = zeros(3,5,size(Q,2));
for i = 1:size(Q,2), [~,P] = sc_fk(Q(:,i),robot); S(:,:,i) = P(:,[1 2 4 6 8]); end
A = reshape(S(:,1:4,:),3,[]); B = reshape(S(:,2:5,:),3,[]);
E = squeeze(S(:,5,:));
end


function d = dsegAll(C, A, B)
d = zeros(1,size(C,2));
AB = B - A; L2 = max(sum(AB.^2,1),1e-12);
for k = 1:size(C,2)
    p = C(:,k);
    t = min(max(sum((p-A).*AB,1)./L2,0),1);
    d(k) = sqrt(min(sum((p - A - t.*AB).^2,1)));
end
end
