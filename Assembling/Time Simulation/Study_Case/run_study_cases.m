%% RUN_STUDY_CASES  Robustness study of the +-15 deg LPV controller on the two study cases.
%
%   Scenario A - null-space reconfiguration during the transport of tile
%                TILE to avoid a spherical keep-out zone crossed by the
%                nominal arm (sc_koz_A, sized on the A = 15 deg self-motion);
%                end-effector path unchanged.
%   Scenario B - failed latching on the slot of tile TILE, radial back-off,
%                retry.
% Scheduling: progress-based rho (assembly progress, frozen while the arm
% recovers). In scenario A the timing of the path is nominal, so progress
% and clock coincide.
%
% The window starts with tiles 1..TILE-1 docked and TILE..7 in the container.
% For each amplitude A (peak joint deviation from the nominal reference)
% sc_simulate runs RobotLPV_StudyCase.slx (~10 s per run) with the
% controller synthesised for +-15 deg joint deviation (K_10DOF_LPV_analytic4).
% Amplitudes above 15 deg are outside the design bound and show the margin.
%
% Usage:  sc_setup_workspace; build_scenario_model;  (once)
%         SCEN = "A"; run_study_cases     or     SCEN = "B"; run_study_cases

if ~exist('SCEN','var'), SCEN = "A"; end
TILE  = 4;
AMPS  = [0 5 10 15 20 25 30];                  % [deg]
CTRL  = {'K_10DOF_LPV_analytic4.mat', 15};      % file, design bound [deg]
CTRL_SEL = 1;
ctrlDir = fullfile(SC.root,'Control','Less_Unc');

W   = sc_window(TILE, t_vec_slow, q_traj_slow, q_traj, 20, 50);
if SCEN == "A"
    % keep-out zone: placed across the nominal arm sweep and sized so that
    % the 15 deg self-motion clears it (the docked tiles 1-3 only break the
    % sign tie of the self-motion used for the sizing)
    A_KOZ = 15; KOZ_R = 0.20;
    kozTiles.points = [3.8 0 -2.95; 3.8+sqrt(3) 0 -2.95; 3.8+sqrt(3)/2 -1.5 -2.95].';
    qKoz = sc_ref_A(W, A_KOZ, robot, kozTiles);
    koz  = sc_koz_A(W, qKoz, robot, KOZ_R);
    fprintf('KOZ: centre [%s] m, radius %.2f m | nominal arm inside by %.3f m, A = %g deg clears by %.3f m\n', ...
        num2str(koz.center.',4), koz.radius, koz.penNominal, A_KOZ, koz.clearDesign);
end

resFile = fullfile(SC.scDir, sprintf('results_%s.mat', SCEN));
RES = struct([]);                              % fresh campaign (overwrites resFile)

for c = CTRL_SEL
    for A = AMPS
        switch SCEN
            case "A"
                [qref, info] = sc_ref_A(W, A, robot, koz);
                if A == A_KOZ && max(abs(qref(:) - qKoz(:))) > 1e-9
                    error('run_study_cases: the A = %g deg reference differs from the KOZ sizing one.', A);
                end
                base = struct('t',W.t,'qref',qref,'Tsim',W.t(end), ...
                    'latchT',[0 1e6],'latchV',[1 1],'tHold',W.tArrival);
                rhoSet = {'progress', (W.t0 + W.t)};      % no slip: progress = clock
            case "B"
                [S, info] = sc_ref_B(W, A, robot, T_GLOBAL_TRAJ);
                base = struct('t',S.t,'qref',S.qref,'Tsim',S.Tsim, ...
                    'latchT',S.latchT,'latchV',S.latchV,'tHold',S.tReArrival);
                rhoSet = {'progress', S.rhoProg*T_GLOBAL_TRAJ};
        end
        for r = 1:size(rhoSet,1)
            ctrl = sc_controller(fullfile(ctrlDir,CTRL{c,1}), rhoSet{r,2}(1)/T_GLOBAL_TRAJ, base.qref(:,1));
            run = base;
            run.rho = rhoSet{r,2} / ctrl.T_GLOBAL;
            run.ctrl = ctrl; run.placements = W.placements; run.tileIdx = TILE;
            run.label = sprintf('%s | %s | A=%g | rho=%s', SCEN, CTRL{c,1}, A, rhoSet{r,1});
            R = sc_simulate(run);
            M = sc_metrics(R, run.tHold);

            k = numel(RES) + 1;
            RES(k).scen = SCEN; RES(k).ctrl = CTRL{c,1}; RES(k).bound = CTRL{c,2};
            RES(k).A = A; RES(k).rho = rhoSet{r,1}; RES(k).info = info;
            RES(k).M = M; RES(k).wall = R.wallTime; RES(k).R = R;
            fprintf('%-60s | att %.3f/%.3f deg | RW %.3f Nm | track %.2f deg | dock %.1f s | %.1f s\n', ...
                run.label, M.att_max, M.att_hold, M.tau_aocs, M.track_max, M.t_dock, R.wallTime);
        end
    end
    if SCEN == "A", save(resFile,'RES','W','koz','-v7.3'); else, save(resFile,'RES','W','-v7.3'); end
end
