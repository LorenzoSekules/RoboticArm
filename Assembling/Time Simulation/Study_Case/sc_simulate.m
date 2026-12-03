function R = sc_simulate(run)
% SC_SIMULATE  Runs RobotLPV_StudyCase.slx for one study-case run.
%
% run fields:
%   t, qref        local time (1xN) and joint reference (7xN)
%   rho            scheduling variable rho(t) (1xN)
%   latchT, latchV latch_enable breakpoints (step signal)
%   ctrl           struct from sc_controller
%   placements     1x7 tile initial states (1 container, 3 docked)
%   Tsim           stop time
%   tileIdx        active tile
%   label          text label
%
% Returns R with the raw logs (timeseries) and run metadata. Metrics are
% computed by sc_metrics.

mdl = 'RobotLPV_StudyCase';
in  = Simulink.SimulationInput(mdl);

Arm_angles.time = run.t(:);
Arm_angles.signals.values = run.qref.';
Arm_angles.signals.dimensions = 7;

in = in.setVariable('Arm_angles', Arm_angles);
in = in.setVariable('rho_sched',  [run.t(:), run.rho(:)]);
in = in.setVariable('latch_enable', [run.latchT(:), run.latchV(:)]);
in = in.setVariable('q_init',   run.qref(:,1));
in = in.setVariable('xi0_aocs', run.ctrl.xi0_aocs);
in = in.setVariable('xi0_arm',  run.ctrl.xi0_arm);
in = in.setVariable('K0_opt',   run.ctrl.K0_opt);
in = in.setVariable('K_lpv_opt',run.ctrl.K_lpv_opt);
in = in.setVariable('T_sim',    run.Tsim);
for k = 1:7
    in = in.setVariable(sprintf('Tile%d_Placement',k), run.placements(k));
end
% wall-clock guard: a run that degenerates into tiny steps is stopped and
% flagged instead of blocking the whole campaign
if ~isfield(run,'timeout'), run.timeout = 180; end
in = in.setModelParameter('TimeOut', run.timeout);

tic;
out = sim(in);
R.wallTime = toc;
R.run = rmfield(run,'ctrl');
R.run.ctrlFile = run.ctrl.file;
R.errorMessage = out.ErrorMessage;
R.timedOut = R.wallTime >= run.timeout - 1;
if R.timedOut && isempty(R.errorMessage)
    R.errorMessage = sprintf('stopped by TimeOut (%g s wall clock)', run.timeout);
end

names = {'log_att','log_w','log_tau_arm','log_tau_aocs','log_q','log_qd'};
for n = names
    if any(strcmp(out.who, n{1})), R.(n{1}) = out.get(n{1}); end
end
k = run.tileIdx;
for n = {sprintf('log_ant%d',k), sprintf('log_arm%d',k), sprintf('log_dist%d',k)}
    if any(strcmp(out.who, n{1})), R.(regexprep(n{1},'\d+$','')) = out.get(n{1}); end
end
end
