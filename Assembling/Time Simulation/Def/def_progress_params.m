function P = def_progress_params(t_vec_slow, q_traj_slow, q_traj)
% DEF_PROGRESS_PARAMS  Data of the theoretical mission used by the Def scripts.
%
% In RobotLPV_def the scheduling variable is
%
%     rho = t_nom / T_GLOBAL
%
% where t_nom (From Workspace 'Arm_angles_time') is the instant of the
% theoretical mission (slow_down_long, T_plan seconds) the guidance q_nom
% belongs to: q_nom(t) = q_plan(t_nom(t)). Nominal mission: t_nom = t.
% When the guidance holds q_nom (study case B) t_nom, and rho, stop.
%
% Fields:
%   T_plan         length of the theoretical mission [s]
%   tauHold (1x7)  end of the latching pause of tile k [s] (reports)

segLen = 240;                                  % samples per segment in q_traj
col = @(wp) (wp-1)*segLen + 1;
t = t_vec_slow - t_vec_slow(1);

P.tauHold = zeros(1,7);
for k = 1:7
    wpD = 6*k - 1;                             % drop waypoint of tile k (main.m)
    iD = find(vecnorm(q_traj_slow - q_traj(:,col(wpD)),Inf,1) < 1e-9);
    brk = find(diff(iD) > 1, 1);
    if ~isempty(brk), iD = iD(1:brk); end      % first visit = latching pause
    P.tauHold(k) = t(iD(end));
end
if any(diff(P.tauHold) <= 0), error('def_progress_params: latching pauses not in order.'); end
P.T_plan = t(end);
end
