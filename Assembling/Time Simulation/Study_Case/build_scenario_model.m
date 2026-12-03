function build_scenario_model()
% BUILD_SCENARIO_MODEL  Creates RobotLPV_StudyCase.slx from RobotLPV.slx.
%
% The study-case model is a clone of the assembly model that can start in
% the MIDDLE of the assembly (some tiles already placed, others still in the
% container) and simulate only a short window. Changes w.r.t. RobotLPV.slx:
%
%   1) Scheduling: the Clock/T_GLOBAL chain in Subsystem2 is replaced by a
%      From Workspace signal 'rho_sched' (rho in [0,1]), so each run decides
%      how rho evolves (time-based or progress-based).
%   2) Controller integrators start from 'xi0_aocs' / 'xi0_arm', computed so
%      that the I-PD law gives zero torque at the initial rest configuration
%      (P acts on the absolute measured angle, so zero ICs would kick the arm).
%   3) Arm revolute joints start at 'q_init' (rad).
%   4) Tile k starts docked on the antenna if TileK_Placement == 3, in the
%      container otherwise (Depose 6-DOF joint position targets).
%   5) Each One Tile Strategy chart: default transition goes to 'Deposing'
%      when TileK_Placement == 3; the Grabbing -> Deposing transition also
%      requires the new input 'latch_enable' (From Workspace) to be high,
%      which is how a failed latching attempt is commanded.
%   6) To Workspace logging of attitude error, rates, torques, joint angles,
%      and per-tile mating flags / distance to the antenna slot.
%   7) StopTime = 'T_sim', solver daessc with MaxStep 0.5 s.
%
% Re-run this function whenever RobotLPV.slx changes.

scDir = fileparts(mfilename('fullpath'));
src   = fullfile(scDir,'..','RobotLPV.slx');
mdl   = 'RobotLPV_StudyCase';
dst   = fullfile(scDir,[mdl '.slx']);

if bdIsLoaded(mdl), close_system(mdl,0); end
if bdIsLoaded('RobotLPV'), close_system('RobotLPV',0); end
copyfile(src,dst,'f');
load_system(dst);

%% 1) scheduling signal
ss = [mdl '/Subsystem2'];
clk = [ss '/Clock'];
pos = get_param(clk,'Position');
deleteBlockLines(clk);
delete_block(clk);
add_block('simulink/Sources/From Workspace',[ss '/rho_sched'], ...
    'VariableName','rho_sched','Interpolate','on', ...
    'OutputAfterFinalValue','Holding final value','Position',pos);
set_param([ss '/Gain7'],'Gain','1');
add_line(ss,'rho_sched/1','Gain7/1','autorouting','on');

%% 2) integrator initial conditions
set_param([ss '/Integrator'], 'InitialCondition','xi0_aocs');
set_param([ss '/Integrator1'],'InitialCondition','xi0_arm');

%% 3) arm initial configuration (joint k -> block, traced from qm1..qm7)
jointBlocks = {'Revolute Joint','Revolute Joint1','Revolute Joint7', ...
    'Revolute Joint2','Revolute Joint3','Revolute Joint4','Revolute Joint5'};
for j = 1:7
    set_param([mdl '/Robotic Arm/' jointBlocks{j}], ...
        'PositionTargetSpecify','on','PositionTargetPriority','High', ...
        'PositionTargetValue',sprintf('q_init(%d)',j), ...
        'PositionTargetValueUnits','rad');
end

%% 4)-5)-6) tiles
rt = sfroot;
for k = 1:7
    tss = sprintf('%s/Subsystem/Tile%d',mdl,k);
    pv  = sprintf('Tile%d_Placement',k);

    % initial pose: zero relative pose to the antenna slot when placed
    J = find_system([tss '/Depose'],'SearchDepth',1, ...
        'BlockFunction','simmechanics.library.joints.sixdof_joint');
    for p = {'PxPositionTargetValue','PyPositionTargetValue', ...
             'PzPositionTargetValue','SphPositionTargetRotationSequenceAngles'}
        v = get_param(J{1},p{1});
        set_param(J{1},p{1},sprintf('(%s~=3)*(%s)',pv,v));
    end

    % chart: initial state + latch enable
    ch = rt.find('-isa','Stateflow.Chart','Path',[tss '/One Tile Strategy']);
    dP = Stateflow.Data(ch); dP.Name = pv; dP.Scope = 'Parameter';
    dL = Stateflow.Data(ch); dL.Name = 'latch_enable'; dL.Scope = 'Input';

    stStart = ch.find('-isa','Stateflow.State','Name','Start');
    stDep   = ch.find('-isa','Stateflow.State','Name','Deposing');
    trs = ch.find('-isa','Stateflow.Transition');
    for t = trs'
        if isempty(t.Source)                       % default transition
            jn = Stateflow.Junction(ch);
            jn.Position.Center = t.SourceEndpoint + [0 -40];
            t.Destination = jn;
            t1 = Stateflow.Transition(ch); t1.Source = jn; t1.Destination = stDep;
            t1.LabelString = sprintf('[%s == 3]',pv);
            t2 = Stateflow.Transition(ch); t2.Source = jn; t2.Destination = stStart;
            t2.LabelString = '';                    % unconditional fallback (evaluated last)
            t1.ExecutionOrder = 1;
            t2.ExecutionOrder = 2;
        elseif t.Destination == stDep               % Grabbing -> Deposing
            t.LabelString = ['[dist_endpoint <= 0.015 && EA_endpoint<=10*pi/180' ...
                ' && latch_enable > 0.5]'];
        end
    end

    chPos = get_param([tss '/One Tile Strategy'],'Position');
    add_block('simulink/Sources/From Workspace',[tss '/latch_enable'], ...
        'VariableName','latch_enable','Interpolate','off', ...
        'OutputAfterFinalValue','Holding final value', ...
        'Position',[chPos(1)-140 chPos(4)+20 chPos(1)-60 chPos(4)+50]);
    add_line(tss,'latch_enable/1','One Tile Strategy/5','autorouting','on');

    % logging: mating flags and distance to the antenna slot
    addLogger(tss,'One Tile Strategy/1',sprintf('log_arm%d',k),[chPos(3)+40 chPos(4)+20]);
    addLogger(tss,'One Tile Strategy/3',sprintf('log_ant%d',k),[chPos(3)+40 chPos(4)+70]);
    addLogger(tss,'Depose/1',sprintf('log_dist%d',k),[chPos(3)+40 chPos(4)+120]);
end

%% 6) root-level logging
addLogger(mdl,'Gain1/1','log_att',[1500 100]);            % 2*q_err (rad, small angle)
addLogger(mdl,'Integrator/1','log_w',[1500 150]);          % base angular rate
addLogger(mdl,'Subsystem2/1','log_tau_arm',[1500 200]);
addLogger(mdl,'Subsystem2/2','log_tau_aocs',[1500 250]);
addLogger(mdl,'Robotic Arm/1','log_q',[1500 300]);
addLogger(mdl,'Robotic Arm/2','log_qd',[1500 350]);

%% 7) configuration
set_param(mdl,'StopTime','T_sim','ReturnWorkspaceOutputs','on');
% Solver: with 'auto' Simulink picks ode15s, which after each tile release
% chatters on the docking spring-dampers (steps ~2e-4 s, 4500 steps per
% simulated second). daessc (Simscape DAE solver) gives the same results
% ~10x faster; MaxStep 0.5 s also makes the Stateflow docking check (done
% at major steps) independent of StopTime.
set_param(mdl,'Solver','daessc','MaxStep','0.5');

save_system(mdl);
close_system(mdl,0);
fprintf('build_scenario_model: %s written.\n',dst);
end


function deleteBlockLines(blk)
lh = get_param(blk,'LineHandles');
f  = fieldnames(lh);
for i = 1:numel(f)
    h = lh.(f{i}); h = h(h > 0);
    for l = h(:)', delete_line(l); end
end
end


function addLogger(sys,srcPort,varName,xy)
blk = [sys '/' varName];
add_block('simulink/Sinks/To Workspace',blk,'VariableName',varName, ...
    'SaveFormat','Timeseries','Position',[xy(1) xy(2) xy(1)+90 xy(2)+30]);
add_line(sys,srcPort,[varName '/1'],'autorouting','on');
end
