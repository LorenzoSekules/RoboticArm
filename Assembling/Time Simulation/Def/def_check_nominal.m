%% DEF_CHECK_NOMINAL  Nominal run of the whole assembly with RobotLPV_def and checks.
% Needs def_setup_workspace. Runs without the Multibody Explorer and with a
% wall-clock guard (TIMEOUT, s), then reports for each tile when it docked
% compared with the end of its latching pause in the plan (tauHold), and
% checks that rho = t_nom/T_GLOBAL (mission time of the guidance) is the
% clock t/T_GLOBAL, as it must be in the nominal mission.
%
% Usage:  def_setup_workspace; TIMEOUT = 3600; def_check_nominal

if ~exist('TIMEOUT','var'), TIMEOUT = 3600; end
mdl = 'RobotLPV_def';
in  = Simulink.SimulationInput(mdl);
in  = in.setModelParameter('ReturnWorkspaceOutputs','on', ...
    'SimMechanicsOpenEditorOnUpdate','off','TimeOut',TIMEOUT);
tic; outNom = sim(in); wallNom = toc;
if ~isempty(outNom.ErrorMessage), fprintf('sim error: %s\n', outNom.ErrorMessage); end

ta = outNom.get('log_tau');  nd = outNom.get('log_ndocked');
t  = ta.Time(:);  tau = squeeze(ta.Data);  tau = tau(:);  n = squeeze(nd.Data);
fprintf('\nRobotLPV_def nominal run: simulated %.1f s of %s s in %.0f s wall clock.\n', ...
    t(end), get_param(mdl,'StopTime'), wallNom);
fprintf('%5s | %10s | %12s | %9s\n','tile','docked [s]','pause end [s]','wait [s]');
for k = 1:7
    i = find(n >= k - 0.5, 1);
    if isempty(i)
        fprintf('%5d | %10s | %12.1f | %9s\n', k, 'no', PROG.tauHold(k), '-');
    else
        fprintf('%5d | %10.1f | %12.1f | %9.1f\n', k, nd.Time(i), PROG.tauHold(k), ...
            max(0, nd.Time(i) - PROG.tauHold(k)));
    end
end
fprintf('rho = t_nom/T_GLOBAL: max |t - t_nom| = %.3g s  ->  max |rho - t/T_GLOBAL| = %.3g\n', ...
    max(abs(t - tau)), max(abs(t - tau))/T_GLOBAL);
