function build_scenario_model()
% BUILD_SCENARIO_MODEL  Creates RobotLPV_StudyCase_def.slx from Def/RobotLPV_def.slx.
%
% Point-3 version of Study_Case/build_scenario_model.m: the source model
% has the tile latches on the edges and rho = t_nom/T_GLOBAL, t_nom being the
% mission time of the guidance (From Workspace 'Arm_angles_time').
% Changes w.r.t. RobotLPV_def.slx:
%
%   1) Guidance = q_nom + delta: the arm controller gets q_ref = q_nom +
%      delta, with q_nom from the From Workspace 'Arm_angles' and delta from
%      the new From Workspace 'q_delta'. 'Arm_angles_time' (t_nom of the
%      scenario: it stops while the guidance holds q_nom) still gives rho.
%   2) Controller integrators start from 'xi0_aocs' / 'xi0_arm' (bumpless).
%   3) Arm revolute joints start at 'q_init' (rad).
%   4) Tile k starts docked if TileK_Placement == 3, in the container
%      otherwise (Depose 6-DOF joint position targets; the latches have no
%      targets: they follow).
%   5) Each One Tile Strategy chart: default transition goes to 'Deposing'
%      when TileK_Placement == 3; Grabbing -> Deposing also requires
%      'latch_enable' (From Workspace), used to command a failed latching.
%   6) To Workspace logging (as in the old study case) + log_ldist (distance
%      of tile k from its latch on the central tile, used by the docking
%      check). log_rho / log_tau / log_ndocked come from RobotLPV_def.
%   7) StopTime = 'T_sim' (solver daessc, MaxStep 0.5 s, from RobotLPV_def).
%
% Re-run this function whenever Def/RobotLPV_def.slx changes.

scDir = fileparts(mfilename('fullpath'));
src   = fullfile(scDir,'..','RobotLPV_def.slx');
mdl   = 'RobotLPV_StudyCase_def';
dst   = fullfile(scDir,[mdl '.slx']);

if bdIsLoaded(mdl), close_system(mdl,0); end
if bdIsLoaded('RobotLPV_def'), close_system('RobotLPV_def',0); end
copyfile(src,dst,'f');
fileattrib(dst,'+w');
load_system(dst);

%% 1) guidance q_ref = q_nom + delta
ss  = [mdl '/Subsystem2'];
fw  = find_system(ss,'SearchDepth',1,'BlockType','FromWorkspace','VariableName','Arm_angles');
fw  = fw{1};                                                          % Arm_angles = q_nom
pFw = get_param(fw,'Position');
pc  = get_param(fw,'PortConnectivity');
pc  = pc(arrayfun(@(p) ~isempty(p.DstBlock), pc(:)));                % output port
dB  = pc(1).DstBlock; dP = pc(1).DstPort;
deleteBlockLines(fw);
% guidance blocks left of the inports: Arm_angles, q_delta, sum
dx = -230;
set_param(fw,'Position',pFw + [dx 0 dx 0]);
add_block('simulink/Sources/From Workspace',[ss '/q_delta'], ...
    'VariableName','q_delta','Interpolate','on','SampleTime','0', ...
    'OutputAfterFinalValue','Holding final value', ...
    'Position',[pFw(1)+dx pFw(2)+80 pFw(3)+dx pFw(4)+80]);
gs = [ss '/q_ref = q_nom + delta'];
add_block('simulink/Math Operations/Sum',gs,'Inputs','++','IconShape','rectangular', ...
    'Position',[pFw(3)+dx+35 pFw(2)+2 pFw(3)+dx+55 pFw(4)+18]);
phF = get_param(fw,'PortHandles');
phQ = get_param([ss '/q_delta'],'PortHandles');
phS = get_param(gs,'PortHandles');
add_line(ss, phF.Outport(1), phS.Inport(1), 'autorouting','smart');
pQ = get_param(phQ.Outport(1),'Position'); pI = get_param(phS.Inport(2),'Position');
xm = round((pQ(1) + pI(1))/2);
add_line(ss, [pQ; xm pQ(2); xm pI(2); pI]);                 % delta -> sum, drawn by hand
for i = 1:numel(dB)
    phD = get_param(dB(i),'PortHandles');
    add_line(ss, phS.Outport(1), phD.Inport(dP(i)+1), 'autorouting','smart');
end
lh = get_param(fw,'LineHandles'); set_param(lh.Outport(1),'Name','q_nom');
lh = get_param(gs,'LineHandles'); set_param(lh.Outport(1),'Name','q_ref');
lh = get_param([ss '/q_delta'],'LineHandles'); set_param(lh.Outport(1),'Name','delta');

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
    dPar = Stateflow.Data(ch); dPar.Name = pv; dPar.Scope = 'Parameter';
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

    % logging: mating flags, distance to the slot, distance to the latch
    addLogger(tss,'One Tile Strategy/1',sprintf('log_arm%d',k),[chPos(3)+40 chPos(4)+20]);
    addLogger(tss,'One Tile Strategy/3',sprintf('log_ant%d',k),[chPos(3)+40 chPos(4)+70]);
    addLogger(tss,'Depose/1',sprintf('log_dist%d',k),[chPos(3)+40 chPos(4)+120]);
    if k >= 2
        addLogger(tss,'dist_latch/1',sprintf('log_ldist%d',k),[chPos(3)+40 chPos(4)+170]);
    end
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

save_system(mdl);
close_system(mdl,0);
fprintf('build_scenario_model: %s written.\n',dst);
end


function deleteBlockLines(blk)
lh = get_param(blk,'LineHandles');
f  = fieldnames(lh);
for i = 1:numel(f)
    h = lh.(f{i}); h = h(h > 0);
    for l = h(:)', if ishandle(l), delete_line(l); end, end
end
end


function addLogger(sys,srcPort,varName,xy)
blk = [sys '/' varName];
add_block('simulink/Sinks/To Workspace',blk,'VariableName',varName, ...
    'SaveFormat','Timeseries','Position',[xy(1) xy(2) xy(1)+90 xy(2)+30]);
add_line(sys,srcPort,[varName '/1'],'autorouting','on');
end
