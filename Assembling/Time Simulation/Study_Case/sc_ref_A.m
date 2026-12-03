function [qref, info] = sc_ref_A(W, A_deg, robot, koz)
% SC_REF_A  Scenario A - null-space reconfiguration for a keep-out zone.
%
% During the long transport segment [W.tTransport, W.tApproach] (in its
% well-conditioned part, see below) the arm
% uses its 7th DOF (self-motion) to move the elbow away from a keep-out zone
% while the end-effector follows EXACTLY the nominal path. The deviation
%   q_ref(t) = q_nom(t) + delta(t),   J(q_nom) delta ~ 0 (on the manifold)
% has max-norm a(t) = A * 64 tau^3 (1-tau)^3 (C2 bump, peak A at mid
% transport, zero value/rate/acceleration at both ends), so A is directly
% the peak joint deviation to compare with the +-dq of the LPV synthesis.
%
% koz.points: 3xM points of the keep-out zone (arm base frame); the
% self-motion sign is chosen to increase the distance of the intermediate
% joints from them.

if A_deg <= 0
    qref = W.q; info = struct('A',0,'eePosErr',0,'eeOriErr',0,'clearanceGain',0);
    return;
end
A  = deg2rad(A_deg);

% Deviation window: the longest well-conditioned stretch of the transport
% (sigma_min(J) > 0.4). Close to the end of the transport the nominal path
% crosses the shoulder singularity (q2 = 0): there any finite elbow swing
% needs fast counter-rotation of J1/J3, so no planner would reconfigure the
% arm there and the deviation is kept out of it.
tt = W.tTransport:1:W.tApproach;
qq = interp1(W.t, W.q.', tt).';
s6n = zeros(size(tt));
for i = 1:numel(tt), sv = svd(sc_jac(qq(:,i),robot)); s6n(i) = sv(end); end
good = s6n > 0.4;
d = diff([0 good 0]); st = find(d == 1); en = find(d == -1) - 1;
[~, b] = max(en - st);
tA = tt(st(b)) + 5;  tB = tt(en(b)) - 5;
tc = tA:1:tB;                      % 1 s grid
q0c = interp1(W.t, W.q.', tc).';
tau = (tc - tA)/(tB - tA);
a   = A * 64 * tau.^3 .* (1-tau).^3;

% null-space directions with consistent sign along the segment
n = zeros(7,numel(tc));
for i = 1:numel(tc)
    ni = null(sc_jac(q0c(:,i),robot)); ni = ni(:,1);
    if i > 1 && dot(ni,n(:,i-1)) < 0, ni = -ni; end
    n(:,i) = ni;
end

% global sign of the self-motion. The nominal transport passes close to the
% shoulder singularity (q2 ~ 0): a planner would never push the arm through
% it, so the sign is chosen to keep the deviated path well conditioned
% (max of the minimum singular value of J along the path); the keep-out
% zone clearance is the tie-breaker.
iPk = round(numel(tc)/2);
iChk = unique([1:10:numel(tc), iPk]);
sg = [1 -1]; cl = zeros(1,2); s6 = inf(1,2);
for s = 1:2
    for i = iChk(2:end-1)
        qd = selfMotion(q0c(:,i), a(i), sg(s)*n(:,i), robot);
        sv = svd(sc_jac(qd,robot)); s6(s) = min(s6(s), sv(end));
    end
    qd = selfMotion(q0c(:,iPk), A, sg(s)*n(:,iPk), robot);
    cl(s) = clearance(qd, robot, koz) - clearance(q0c(:,iPk), robot, koz);
end
if abs(s6(1) - s6(2)) > 0.02, [~, best] = max(s6); else, [~, best] = max(cl); end
n = sg(best)*n;

delta = zeros(7,numel(tc));
for i = 2:numel(tc)-1
    delta(:,i) = selfMotion(q0c(:,i), a(i), n(:,i), robot) - q0c(:,i);
end

% smooth interpolation of the deviation on the fine time grid
dFine = zeros(size(W.q));
in = W.t >= tA & W.t <= tB;
dFine(:,in) = interp1(tc, delta.', W.t(in), 'spline').';
qref = W.q + dFine;

% check that the end-effector really stays on the nominal path
idx = find(in); idx = idx(1:20:end);
ep = 0; eo = 0;
for i = idx
    e = sc_pose_err(sc_fk(W.q(:,i),robot), sc_fk(qref(:,i),robot));
    ep = max(ep, norm(e(1:3))); eo = max(eo, norm(e(4:6)));
end
[~,P0] = sc_fk(q0c(:,iPk),robot);
[~,P1] = sc_fk(q0c(:,iPk)+delta(:,iPk),robot);

% continuity check of the deviation (a jump means a branch switch)
info.maxJump_deg = rad2deg(max(vecnorm(diff(delta,1,2),Inf,1)));
if info.maxJump_deg > 1
    warning('sc_ref_A: deviation jumps by %.1f deg between 1-s samples (A = %g deg).', ...
        info.maxJump_deg, A_deg);
end
info.window = [tA tB];
info.minSigma = s6(best);
info.sign = sg(best);
info.A = A_deg;
info.peakDelta_deg = rad2deg(delta(:,iPk));
info.eePosErr = ep;                     % [m]
info.eeOriErr = rad2deg(eo);            % [deg]
info.clearanceGain = cl(best);          % [m] at peak
info.elbowShift = max(vecnorm(P1(:,2:7)-P0(:,2:7)));   % [m]
end


function q = selfMotion(q0, aMax, nDir, robot)
% Integrates the self-motion from q0 until max|q-q0| = aMax (EE pose fixed).
% The direction is propagated by projecting the previous one on the null
% space, ni = (I - J^+ J) nPrev: continuous even where the null space is
% ill-conditioned (a fresh null(J) can switch direction there).
T0 = sc_fk(q0,robot);
q = q0; nPrev = nDir/norm(nDir); h = deg2rad(0.25);
while max(abs(q-q0)) < aMax
    Jq = sc_jac(q,robot);
    ni = nPrev - pinv(Jq)*(Jq*nPrev); %utile dalla seconda iterazione in poi
    ni = ni/norm(ni);
    nPrev = ni;
    step = min(h, aMax - max(abs(q-q0)) + 1e-12);
    q = q + step * ni / max(abs(ni));
    for it = 1:3     % project back on the manifold (EE pose of q0)
        q = q + pinv(sc_jac(q,robot)) * sc_pose_err(T0, sc_fk(q,robot));
    end
end
end


function c = clearance(q, robot, koz)
% With d = [2 0 2 0 2 0 1.15] shoulder (P2) and wrist centre (P6) are fixed
% during self-motion: only the elbow (P4) moves, so it sets the clearance.
[~,P] = sc_fk(q,robot);
c = min(vecnorm(koz.points - P(:,4)));
end
