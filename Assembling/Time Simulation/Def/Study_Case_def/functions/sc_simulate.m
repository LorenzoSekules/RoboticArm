function R = sc_simulate(run)
% SC_SIMULATE  Runs RobotLPV_StudyCase_def.slx for one study-case run.
%
% run fields:
%   t, qref        local time (1xN) and guidance q_ref = q_nom + delta (7xN)
%   qnom           nominal angles q_nom of the scenario (7xN): Arm_angles;
%                  delta = qref - qnom goes to the From Workspace 'q_delta'
%   tnom           mission time of q_nom (1xN, global): Arm_angles_time;
%                  it stops while the guidance holds q_nom
%   latchT, latchV latch_enable breakpoints (step signal)
%   ctrl           struct from sc_controller
%   placements     1x7 tile initial states (1 container, 3 docked)
%   Tsim           stop time
%   tileIdx        active tile
%   label          text label
%
% rho = t_nom/T_GLOBAL is computed inside the model (Gain7) from the
% mission time of the guidance and logged in R.log_rho.
% Returns R with the raw logs (timeseries) and run metadata. Metrics are
% computed by sc_metrics.

mdl = 'RobotLPV_StudyCase_def';
in  = Simulink.SimulationInput(mdl);

Arm_angles.time = run.t(:);
Arm_angles.signals.values = run.qnom.';
Arm_angles.signals.dimensions = 7;
q_delta.time = run.t(:);
q_delta.signals.values = (run.qref - run.qnom).';
q_delta.signals.dimensions = 7;
Arm_angles_time.time = run.t(:);
Arm_angles_time.signals.values = run.tnom(:);
Arm_angles_time.signals.dimensions = 1;

in = in.setVariable('Arm_angles', Arm_angles);
in = in.setVariable('q_delta',  q_delta);
in = in.setVariable('Arm_angles_time', Arm_angles_time);
in = in.setVariable('latch_enable', [run.latchT(:), run.latchV(:)]);
in = in.setVariable('q_init',   run.qref(:,1));
in = in.setVariable('xi0_aocs', run.ctrl.xi0_aocs);
in = in.setVariable('xi0_arm',  run.ctrl.xi0_arm);
in = in.setVariable('K0_opt',   run.ctrl.K0_opt);
in = in.setVariable('K_lpv_opt',run.ctrl.K_lpv_opt);
in = in.setVariable('T_GLOBAL', run.ctrl.T_GLOBAL);
in = in.setVariable('T_sim',    run.Tsim);
for k = 1:7
    in = in.setVariable(sprintf('Tile%d_Placement',k), run.placements(k));
end
% wall-clock guard: a run that degenerates into tiny steps is stopped and
% flagged instead of blocking the whole campaign
if ~isfield(run,'timeout'), run.timeout = 180; end
in = in.setModelParameter('TimeOut', run.timeout, 'SimMechanicsOpenEditorOnUpdate','off');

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

names = {'log_att','log_w','log_tau_arm','log_tau_aocs','log_q','log_qd', ...
         'log_rho','log_tau','log_ndocked'};
for n = names
    if any(strcmp(out.who, n{1})), R.(n{1}) = out.get(n{1}); end
end
k = run.tileIdx;
for n = {sprintf('log_ant%d',k), sprintf('log_arm%d',k), sprintf('log_dist%d',k), sprintf('log_ldist%d',k)}
    if any(strcmp(out.who, n{1})), R.(regexprep(n{1},'\d+$','')) = out.get(n{1}); end
end
end
