function [S, info] = sc_ref_B(W, A_deg, robot, T_GLOBAL, opt)
% SC_REF_B  Scenario B - failed latching, radial back-off and retry.
%
% The arm brings tile k to its slot as in the nominal plan, but the latch
% does not engage (latch_enable = 0 from the start of the approach). After
% opt.Tfail seconds the failure is declared and the arm backs off: the
% end-effector moves RADIALLY away from the antenna centre (in the antenna
% plane, away from the central-tile edge where the latch sits) keeping its
% orientation. The back-off is the minimum-norm joint motion (several joints
% move) and its size d is chosen so that the peak joint excursion equals A.
% After a diagnosis wait the arm re-approaches the slot and the latch is
% enabled. Timeline after the nominal arrival on the slot:
%   Tfail (latch attempt) | Tout back-off | Twait | Tback re-approach | Tpost
% All moves are quintic (zero rate/acceleration at the ends).
%
% Outputs (S): t, qref (guidance = q_nom + delta), qnom (nominal angles:
% they stop on the slot from the failed arrival to the re-arrival, then the
% latching pause goes on), tnom (mission time of q_nom, global: it stops
% with q_nom; rho = tnom/T_GLOBAL), latchT, latchV, rhoProg (= tnom/T_GLOBAL,
% the progress-based rho of the old study case), Tsim.

if nargin < 5, opt = struct(); end
opt = setDefault(opt,'Tfail',10);
opt = setDefault(opt,'Tout',30);
opt = setDefault(opt,'Twait',30);
opt = setDefault(opt,'Tback',60);
opt = setDefault(opt,'Tpost',50);
opt = setDefault(opt,'antennaCenter',[3.8; 0; -2.95]);   % centre of tile 1 (arm base frame)

tArr = W.tArrival;
qD   = W.qDrop;
TD   = sc_fk(qD,robot);

r = TD(1:3,4) - opt.antennaCenter; r(3) = 0; r = r/norm(r);   % radial, in plane

% size of the back-off giving a peak joint excursion of A
A = deg2rad(A_deg);
if A > 0
    g = @(d) max(abs(ikDisp(qD,TD,d*r,robot) - qD)) - A;
    dHi = 0.1; while g(dHi) < 0, dHi = 2*dHi; end
    d = fzero(g,[0 dHi]);
else
    d = 0;
end
qOut = ikDisp(qD,TD,d*r,robot);
dq   = qOut - qD;
eOut = sc_pose_err(sc_fk(qOut,robot), TD);

% timeline
dt   = median(diff(W.t));
keep = W.t <= tArr + 1e-9;
t    = W.t(keep);
q    = W.q(:,keep);
blocks = {
    opt.Tfail, @(s) qD + 0*s
    opt.Tout,  @(s) qD + dq*s
    opt.Twait, @(s) qOut + 0*s
    opt.Tback, @(s) qOut - dq*s
    opt.Tpost, @(s) qD + 0*s };
tCur = tArr;
for b = 1:size(blocks,1)
    Tb = blocks{b,1};
    tb = (dt:dt:Tb);  if tb(end) < Tb, tb = [tb Tb]; end %#ok<AGROW>
    tauB = tb/Tb;
    sB = 10*tauB.^3 - 15*tauB.^4 + 6*tauB.^5;
    t = [t, tCur + tb]; %#ok<AGROW>
    q = [q, blocks{b,2}(sB)]; %#ok<AGROW>
    tCur = tCur + Tb;
end

Textra = opt.Tfail + opt.Tout + opt.Twait + opt.Tback;
tReArr = tArr + Textra;
slip   = min(max(t - tArr,0), Textra);

S.t       = t;
S.qref    = q;
S.latchT  = [0, W.tApproach, tReArr];
S.latchV  = [1, 0, 1];
S.qnom    = interp1(W.t, W.q.', min(t - slip, W.t(end))).';   % q_nom stops while slipping
S.tnom    = W.t0 + t - slip;                                   % its mission time
S.rhoProg = S.tnom/T_GLOBAL;
S.Tsim    = t(end);
S.tReArrival = tReArr;
S.tBackoff   = [tArr + opt.Tfail, tArr + opt.Tfail + opt.Tout];

info.A = A_deg;
info.backoff_m = d;
info.dq_deg = rad2deg(dq);
info.radialDir = r;
info.eePosErr = norm(eOut(1:3) - d*r);       % should be ~0
info.eeOriErr = rad2deg(norm(eOut(4:6)));
info.opt = opt;
end


function q = ikDisp(q0, T0, dp, robot)
% Minimum-norm IK continuation: same orientation, position shifted by dp.
Tdes = T0; Tdes(1:3,4) = Tdes(1:3,4) + dp;
q = q0;
for it = 1:60
    e = sc_pose_err(Tdes, sc_fk(q,robot));
    if norm(e) < 1e-10, break; end
    q = q + pinv(sc_jac(q,robot)) * e;
end
end


function s = setDefault(s,f,v)
if ~isfield(s,f) || isempty(s.(f)), s.(f) = v; end
end
