function M = sc_metrics(R, tHoldFrom)
% SC_METRICS  Performance metrics of one study-case run.
%   tHoldFrom: start of the final hold (fine-pointing window), local time.
%
% Requirements recalled from LPV_def.m:
%   base wobble during arm motion   <= 3.0 deg
%   base fine pointing at rest      <= 0.5 deg
%   reaction wheel torque           <= 0.82 Nm
%   arm joint torque                <= 1500 Nm

M.ok = isempty(R.errorMessage) && isfield(R,'log_att');
if ~M.ok
    M.att_max = NaN; M.att_hold = NaN; M.tau_aocs = NaN; M.tau_arm = NaN;
    M.track_max = NaN; M.t_dock = NaN; M.dist_end = NaN; M.w_max = NaN;
    return;
end
t   = R.log_att.Time;
att = rad2deg(vecnorm(squeeze(R.log_att.Data),2,2));   % 2*q_err ~ rotation angle
M.att_max  = max(att);
M.att_hold = max(att(t >= tHoldFrom));
M.tau_aocs = max(abs(R.log_tau_aocs.Data(:)));
M.tau_arm  = max(abs(R.log_tau_arm.Data(:)));
M.w_max    = rad2deg(max(vecnorm(squeeze(R.log_w.Data),2,2)));

q    = squeeze(R.log_q.Data);
if size(q,1) == 7 && size(q,2) ~= 7, q = q.'; end
qr   = interp1(R.run.t, R.run.qref.', R.log_q.Time);
M.track_max = rad2deg(max(abs(qr(:) - q(:))));

ant = R.log_ant.Data(:);
i = find(ant > 0.5, 1);
if isempty(i), M.t_dock = NaN; else, M.t_dock = R.log_ant.Time(i); end
M.dist_end = R.log_dist.Data(end);
end
