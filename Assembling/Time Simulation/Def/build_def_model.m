function build_def_model()
% BUILD_DEF_MODEL  Creates Def/RobotLPV_def.slx (point 3) from ../RobotLPV.slx.
%
% RobotLPV.slx is never modified: it is copied and the copy is edited, so
% this function can be re-run whenever the original model changes.
% Changes w.r.t. RobotLPV.slx:
%
%  A) Scheduling variable rho = mission time of the guidance (Subsystem2).
%     The guidance is the From Workspace 'Arm_angles' of RobotLPV (q_nom,
%     kept as it is) plus the From Workspace 'Arm_angles_time' (t_nom: the
%     instant of the theoretical mission that q_nom belongs to,
%     q_nom(t) = q_plan(t_nom(t))). Arm_angles_time replaces the Clock
%     feeding Gain7 (1/T_GLOBAL), so
%         rho = t_nom / T_GLOBAL   (completed fraction of the mission)
%     Nominal mission: t_nom = t, the same rho as RobotLPV and the LPV
%     synthesis. When the guidance holds q_nom (study case B), t_nom - and
%     rho - stop with it. t_nom and rho are logged (log_tau, log_rho); the
%     number of docked tiles (new Outport of Subsystem) is logged at root
%     (log_ndocked).
%
%  B) Tile latches on the edges (Subsystem, Tile1..Tile7).
%     One latch per shared edge, at the edge midpoint and mid-thickness:
%     12 latches, pairs (1,2..7) and (2,3),(3,4),(4,5),(5,6),(6,7),(2,7).
%     Each tile gets a Rigid Transform from its reference frame R (centre,
%     mid-thickness) to the midpoint of each shared edge, exposed through a
%     Connection Port 'Latch Tj'. 'Latch Ta-Tb' (in Subsystem) is a 6-DOF
%     spring-damper between the two edge frames (same force law as the old
%     Depose joints, constants K/C_latch_* from def_latch_params), active
%     when both tiles are docked (Docked_a * Docked_b).
%     Tile k >= 2: the old Depose joint (slot in the void under the tile,
%     tied to the antenna support) carries no load any more (gate = 0): it
%     only keeps the initial-pose targets and the slot-distance sensing.
%     Its docking check (chart inputs dist/EA) now uses latch T1-Tk, i.e.
%     the pose of tile k relative to the central tile.
%     Tile 1 keeps its interface with the antenna support (Depose on the
%     brick), now the only connection of the antenna to the support.
%     Each tile outputs 'Docked' (= Antenna_Mating of its chart).
%     Subsystem is re-drawn without long lines: tiles in one column, latches
%     in another, physical connections through Simscape Connection Labels
%     ('End_effector', 'Container', 'Antenna_support', 'LatchAB_TA', 'LatchAB_TB')
%     and signals through local Goto/From ('Docked_Tk', 'dist_latch_Tk',
%     'EA_latch_Tk'); the old slot transforms are renamed 'Slot Tk'.
%
%  C) Solver daessc, MaxStep 0.5 s (ode15s chatters on the docking
%     spring-dampers; same results about 10x faster, see Study_Case).
%
% Workspace: def_setup_workspace (data, guidance Arm_angles + Arm_angles_time,
% PROG, latch constants, controller).

defDir = fileparts(mfilename('fullpath'));
src = fullfile(defDir,'..','RobotLPV.slx');
mdl = 'RobotLPV_def';
dst = fullfile(defDir,[mdl '.slx']);

if bdIsLoaded(mdl), close_system(mdl,0); end
if bdIsLoaded('RobotLPV'), close_system('RobotLPV',0); end
copyfile(src,dst,'f');
fileattrib(dst,'+w');
load_system(dst);
load_system('simulink'); load_system('sm_lib'); load_system('nesl_utility');
RT_LIB = sprintf('sm_lib/Frames and\nTransforms/Rigid\nTransform');
CP_LIB = 'nesl_utility/Connection Port';

%% Geometry: slot centres in the antenna (Endpoint) frame = tile centres
cStr = {'[0 0 0]','[0 -sqrt(3) 0]','[-1.5 -sqrt(3)/2 0]','[-1.5 +sqrt(3)/2 0]', ...
        '[0 sqrt(3) 0]','[1.5 +sqrt(3)/2 0]','[1.5 -sqrt(3)/2 0]'};
c = cell2mat(cellfun(@str2num,cStr(:),'uni',0));
ssA = [mdl '/Subsystem'];
for k = 2:7   % consistency with the slot transforms of the model
    v = str2num(get_param(sprintf('%s/Rigid Transform%d',ssA,k),'TranslationCartesianOffset')); %#ok<ST2NM>
    if norm(v - c(k,:)) > 1e-12, error('build_def_model: slot %d differs from the model.',k); end
end
E = [1 2;1 3;1 4;1 5;1 6;1 7;2 3;3 4;4 5;5 6;6 7;2 7];
if any(abs(vecnorm(c(E(:,1),:) - c(E(:,2),:),2,2) - sqrt(3)) > 1e-12)
    error('build_def_model: latch pairs are not neighbours.');
end

%% B1) Tiles: latch frames, ports, Docked output, docking check
rIdx = zeros(7);                         % rIdx(a,b): RConn index on Tile a of port 'Latch Tb'
for k = 1:7
    ts = sprintf('%s/Tile%d',ssA,k);
    sol = [ts '/Tile'];
    phS = get_param(sol,'PortHandles');
    if numel(phS.RConn) ~= 1, error('build_def_model: Tile%d solid R port not found.',k); end
    pS = get_param(sol,'Position');
    nb = sort([E(E(:,1)==k,2); E(E(:,2)==k,1)]).';
    x0 = pS(3) + 220;  y0 = pS(4) + 60;
    for i = 1:numel(nb)
        j  = nb(i);
        y  = y0 + 70*(i-1);
        fr = sprintf('%s/Latch frame T%d',ts,j);
        add_block(RT_LIB, fr, 'Position',[x0 y x0+40 y+40]);
        set_param(fr,'RotationMethod','None','TranslationMethod','Cartesian', ...
            'TranslationCartesianOffset',sprintf('(%s - %s)/2',cStr{j},cStr{k}), ...
            'TranslationCartesianOffsetUnits','m');
        cp = sprintf('%s/Latch T%d',ts,j);
        add_block(CP_LIB, cp, 'Side','Right','Position',[x0+160 y+13 x0+190 y+27]);
        phF = get_param(fr,'PortHandles'); phC = get_param(cp,'PortHandles');
        add_line(ts, phS.RConn(1), phF.LConn(1), 'autorouting','smart');
        add_line(ts, phF.RConn(1), phC.RConn(1), 'autorouting','smart');
    end
    % RConn order on the Tile block = right-side ports sorted by port number
    cps = find_system(ts,'SearchDepth',1,'BlockType','PMIOPort','Side','Right');
    num = cellfun(@(b) str2double(get_param(b,'Port')), cps);
    [~,ord] = sort(num); cps = cps(ord);
    for i = 1:numel(cps)
        tok = regexp(get_param(cps{i},'Name'),'^Latch T(\d)$','tokens','once');
        if ~isempty(tok), rIdx(k,str2double(tok{1})) = i; end
    end

    % Docked = Antenna_Mating
    pC = get_param([ts '/One Tile Strategy'],'Position');
    add_block('simulink/Sinks/Out1',[ts '/Docked'], ...
        'Position',[pC(3)+260 pC(4)+60 pC(3)+290 pC(4)+74]);
    add_line(ts,'One Tile Strategy/3','Docked/1','autorouting','smart');

    if k >= 2
        % docking check on latch T1-Tk instead of the slot under the tile
        delete_line(ts,'Depose/1','One Tile Strategy/1');
        delete_line(ts,'Depose/2','One Tile Strategy/2');
        add_block('simulink/Sources/In1',[ts '/dist_latch'], ...
            'Position',[pC(1)-260 pC(2)-80 pC(1)-230 pC(2)-66]);
        add_block('simulink/Sources/In1',[ts '/EA_latch'], ...
            'Position',[pC(1)-260 pC(2)-40 pC(1)-230 pC(2)-26]);
        add_line(ts,'dist_latch/1','One Tile Strategy/1','autorouting','smart');
        add_line(ts,'EA_latch/1','One Tile Strategy/2','autorouting','smart');
        pD = get_param([ts '/Depose'],'Position');
        add_block('simulink/Sinks/Terminator',[ts '/Slot EA (unused)'], ...
            'Position',[pD(3)+60 pD(4)+10 pD(3)+80 pD(4)+30]);
        add_line(ts,'Depose/2','Slot EA (unused)/1','autorouting','smart');
        % no load on the old slot joint
        delete_line(ts,'One Tile Strategy/3','Depose/1');
        add_block('simulink/Sources/Constant',[ts '/No slot load'],'Value','0', ...
            'Position',[pD(1)-120 pD(2)-60 pD(1)-90 pD(2)-40]);
        add_line(ts,'No slot load/1','Depose/1','autorouting','smart');
    end
end

%% B2) Latch template (from a Depose subsystem)
tpl = [ssA '/Latch template'];
add_block([ssA '/Tile4/Depose'], tpl, 'Position',[1200 0 1350 80]);
rm = [find_system(tpl,'SearchDepth',1,'BlockType','Scope'); ...
      find_system(tpl,'SearchDepth',1,'BlockType','ToWorkspace')];
for i = 1:numel(rm), deleteBlockLines(rm{i}); delete_block(rm{i}); end
deleteDanglingLines(tpl);
J = find_system(tpl,'SearchDepth',1,'BlockFunction','simmechanics.library.joints.sixdof_joint');
set_param(J{1},'PxPositionTargetSpecify','off','PyPositionTargetSpecify','off', ...
    'PzPositionTargetSpecify','off','SphPositionTargetSpecify','off');
set_param([tpl '/Force/Constant'], 'Value','K_latch_force');
set_param([tpl '/Force/Constant1'],'Value','C_latch_force');
set_param([tpl '/Torque/Constant'], 'Value','K_latch_torque');
set_param([tpl '/Torque/Constant1'],'Value','C_latch_torque');
% gate = Docked_a * Docked_b
inA = [tpl '/Antenna_Mating'];
pcA = get_param(inA,'PortConnectivity');
dB = pcA(1).DstBlock; dP = pcA(1).DstPort;
deleteBlockLines(inA);
set_param(inA,'Name','Docked_a');
pA = get_param([tpl '/Docked_a'],'Position');
add_block('simulink/Sources/In1',[tpl '/Docked_b'],'Position',pA + [0 50 0 50]);
add_block('simulink/Math Operations/Product',[tpl '/Gate'],'Inputs','2', ...
    'Position',[pA(3)+60 pA(2) pA(3)+90 pA(2)+60]);
add_line(tpl,'Docked_a/1','Gate/1','autorouting','smart');
add_line(tpl,'Docked_b/1','Gate/2','autorouting','smart');
phG = get_param([tpl '/Gate'],'PortHandles');
for i = 1:numel(dB)
    phD = get_param(dB(i),'PortHandles');
    add_line(tpl, phG.Outport(1), phD.Inport(dP(i)+1), 'autorouting','smart');
end
set_param([tpl '/Tile'],'Name','Tile b');       % follower (joint F, sensor F)
set_param([tpl '/Tile b'],'Side','Right');
set_param([tpl '/Antenna'],'Name','Tile a');    % base (joint B, sensor B)
set_param([tpl '/dist_Tile-Antenna'],'Name','dist');
set_param([tpl '/norm_EA_Tile-Ant'],'Name','EA');

%% B3) Antenna assembly (Subsystem): 12 latches, wiring by name
% No long lines: every connection goes through a name.
%   physical (Simscape Connection Label): 'End_effector', 'Container',
%     'Antenna_support' (brick), 'LatchAB_TA' / 'LatchAB_TB' (e.g. Latch12_T1)
%   signals (Goto/From, local): 'Docked_Tk', 'dist_latch_Tk', 'EA_latch_Tk'
wireAssembly(ssA, E, rIdx, tpl);
delete_block(tpl);

%% A) Subsystem2: rho = mission time of the guidance / T_GLOBAL
% The guidance gives q_nom (From Workspace 'Arm_angles', untouched) and the
% instant of the theoretical mission q_nom belongs to (From Workspace
% 'Arm_angles_time'). The latter replaces the Clock feeding Gain7.
s2 = [mdl '/Subsystem2'];
fw = find_system(s2,'SearchDepth',1,'BlockType','FromWorkspace');
if numel(fw) ~= 1 || ~strcmp(get_param(fw{1},'VariableName'),'Arm_angles')
    error('build_def_model: From Workspace ''Arm_angles'' not found in Subsystem2.');
end
set_param(fw{1},'SampleTime','0');   % explicit continuous (it inherited it: no warning)
lhF = get_param(fw{1},'LineHandles');
set_param(lhF.Outport(1),'Name','q_nom');

clk  = find_system(s2,'SearchDepth',1,'BlockType','Clock');
pClk = get_param(clk{1},'Position');
deleteBlockLines(clk{1}); delete_block(clk{1});
add_block('simulink/Sources/From Workspace',[s2 '/Arm_angles_time'], ...
    'VariableName','Arm_angles_time','Interpolate','on','SampleTime','0', ...
    'OutputAfterFinalValue','Holding final value', ...
    'Position',[pClk(1)-52 pClk(2)-2 pClk(1)+48 pClk(4)+2]);
add_line(s2,'Arm_angles_time/1','Gain7/1','autorouting','smart');
lhT = get_param([s2 '/Arm_angles_time'],'LineHandles');
set_param(lhT.Outport(1),'Name','t_nom');

% logging of t_nom (tau) and rho
pG = get_param([s2 '/Gain7'],'Position');
add_block('simulink/Sinks/To Workspace',[s2 '/log_rho'],'VariableName','log_rho', ...
    'SaveFormat','Timeseries','Position',[pG(3)+40 pG(4)+30 pG(3)+130 pG(4)+60]);
add_line(s2,'Gain7/1','log_rho/1','autorouting','smart');
add_block('simulink/Sinks/To Workspace',[s2 '/log_tau'],'VariableName','log_tau', ...
    'SaveFormat','Timeseries','Position',[pClk(1)-45 pClk(2)+50 pClk(1)+45 pClk(2)+80]);
add_line(s2,'Arm_angles_time/1','log_tau/1','autorouting','smart');

% root: number of docked tiles (logged only)
pS = get_param([mdl '/Subsystem'],'Position');
add_block('simulink/Sinks/To Workspace',[mdl '/log_ndocked'],'VariableName','log_ndocked', ...
    'SaveFormat','Timeseries','Position',[pS(3)+80 pS(2)-70 pS(3)+170 pS(2)-40]);
add_line(mdl,'Subsystem/1','log_ndocked/1','autorouting','smart');

%% C) configuration and notes
set_param(mdl,'Solver','daessc','MaxStep','0.5');
note = Simulink.Annotation([mdl '/note']);
note.Text = sprintf(['RobotLPV_def (built by Def/build_def_model.m from RobotLPV.slx)\n' ...
    '- Guidance (Subsystem2): Arm_angles = q_nom (as in RobotLPV) and Arm_angles_time = t_nom,\n' ...
    '  the instant of the theoretical mission q_nom belongs to (stops when q_nom stops).\n' ...
    '- rho = t_nom/T_GLOBAL (Gain7, in place of the Clock): nominal -> t_nom = t.\n' ...
    '- Tile latches: one per shared edge at the edge midpoint (Subsystem/Latch Ta-Tb),\n' ...
    '  active when both tiles are docked; only Tile1 is tied to the antenna support.\n' ...
    '- Workspace: Def/def_setup_workspace.m']);
note.Position = [-300 -250];
save_system(mdl);
close_system(mdl,0);
fprintf('build_def_model: %s written.\n',dst);
end


function wireAssembly(ss, E, rIdx, tpl)
% Lays out Subsystem (antenna assembly) and connects it by names.
SUP = 'Antenna_support'; EE = 'End_effector'; CO = 'Container';

% 1) remove all the lines of the original layout: everything is re-connected
L = find_system(ss,'SearchDepth',1,'FindAll','on','Type','line');
for h = L(:)', if ishandle(h), delete_line(h); end, end

% 2) external ports of the subsystem
pp = {'End effector',EE; 'Container',CO; 'Endpoint',SUP};
for i = 1:3
    set_param([ss '/' pp{i,1}],'Orientation','right', ...
        'Position',[40 -300+60*(i-1) 70 -286+60*(i-1)]);
    ph = get_param([ss '/' pp{i,1}],'PortHandles');
    attachLabel(ss, ph.RConn(1), pp{i,2});
end

% 3) tiles (one column)
y = 0;
for k = 1:7
    t  = sprintf('%s/Tile%d',ss,k);
    nR = 2 + nnz(rIdx(k,:));                   % Docked + slot + latch ports
    h  = 40*(nR + 1);
    set_param(t,'Position',[320 y 480 y+h]);
    ph = get_param(t,'PortHandles');
    attachLabel(ss, ph.LConn(1), EE);
    attachLabel(ss, ph.LConn(2), CO);
    attachGoto(ss, ph.Outport(1), sprintf('Docked_T%d',k));
    if k >= 2
        attachFrom(ss, ph.Inport(1), sprintf('dist_latch_T%d',k));
        attachFrom(ss, ph.Inport(2), sprintf('EA_latch_T%d',k));
        % old slot frame (no load any more, kept for the initial pose)
        rt = sprintf('%s/Rigid Transform%d',ss,k);
        set_param(rt,'Name',sprintf('Slot T%d',k));
        rt = sprintf('%s/Slot T%d',ss,k);
        set_param(rt,'Orientation','left');
        p  = get_param(ph.RConn(1),'Position');
        set_param(rt,'Position',[p(1)+60 p(2)-20 p(1)+100 p(2)+20]);
        phR = get_param(rt,'PortHandles');
        add_line(ss, ph.RConn(1), phR.RConn(1), 'autorouting','smart');
        attachLabel(ss, phR.LConn(1), SUP);
    else
        attachLabel(ss, ph.RConn(1), SUP);     % central tile on the brick
    end
    for j = find(rIdx(k,:))
        attachLabel(ss, ph.RConn(rIdx(k,j)), latchLabel(sort([k j]), k));
    end
    y = y + h + 140;
end

% 4) latches (second column)
for e = 1:size(E,1)
    a = E(e,1); b = E(e,2);
    Lb = sprintf('%s/Latch T%d-T%d',ss,a,b);
    yl = (e-1)*200;
    add_block(tpl, Lb, 'Position',[1000 yl 1160 yl+120]);
    ph = get_param(Lb,'PortHandles');
    attachFrom(ss, ph.Inport(1), sprintf('Docked_T%d',a));
    attachFrom(ss, ph.Inport(2), sprintf('Docked_T%d',b));
    attachLabel(ss, ph.LConn(1), latchLabel([a b], a));
    attachLabel(ss, ph.RConn(1), latchLabel([a b], b));
    if a == 1                                   % docking check of tile b
        attachGoto(ss, ph.Outport(1), sprintf('dist_latch_T%d',b));
        attachGoto(ss, ph.Outport(2), sprintf('EA_latch_T%d',b));
    else
        attachTerm(ss, ph.Outport(1)); attachTerm(ss, ph.Outport(2));
    end
end

% 5) number of docked tiles -> Outport 'n_docked' (logged at root)
nd = [ss '/Docked tiles'];
add_block('simulink/Math Operations/Sum',nd,'Inputs',repmat('+',1,7), ...
    'IconShape','rectangular','Position',[1000 -330 1030 -110]);
phN = get_param(nd,'PortHandles');
for k = 1:7, attachFrom(ss, phN.Inport(k), sprintf('Docked_T%d',k)); end
add_block('simulink/Sinks/Out1',[ss '/n_docked'],'Position',[1100 -227 1130 -213]);
add_line(ss,'Docked tiles/1','n_docked/1','autorouting','smart');

% 6) notes
addNote(ss,[320 -110], sprintf(['TILES  (T1 = central tile, the only one tied to the antenna support;\n' ...
    'T2..T7 = outer ring, held by the latches only)']));
addNote(ss,[1000 -80], sprintf(['LATCHES  one per shared edge, at the edge midpoint (mid-thickness),\n' ...
    'active when both tiles are docked. Latch T1-Tk also gives tile k its\n' ...
    'docking check (dist_latch_Tk, EA_latch_Tk).']));
addNote(ss,[1000 -380], 'NUMBER OF DOCKED TILES  ->  log_ndocked (root)');
end


function s = latchLabel(ab, side)
s = sprintf('Latch%d%d_T%d', ab(1), ab(2), side);   % must be a valid variable name
end


function [p, side] = portSide(port)
% side of the block the port is on: 'left', 'right', 'top', 'bottom'
p  = get_param(port,'Position');
bp = get_param(get_param(port,'Parent'),'Position');
if     p(2) < bp(2), side = 'top';
elseif p(2) > bp(4), side = 'bottom';
elseif p(1) >= (bp(1) + bp(3))/2, side = 'right';
else,  side = 'left';
end
end


function n = freeName(sys, base)
n = base; i = 1;
while getSimulinkBlockHandle([sys '/' n]) ~= -1
    i = i + 1; n = sprintf('%s %d', base, i);
end
end


function attachLabel(sys, port, txt)
% Simscape Connection Label next to a physical port
[p, side] = portSide(port);
n = freeName(sys, ['Label ' txt]);
switch side            % the label's own port faces the block
    case 'right',  pos = [p(1)+40 p(2)-10 p(1)+60 p(2)+10]; ori = 'right';
    case 'left',   pos = [p(1)-60 p(2)-10 p(1)-40 p(2)+10]; ori = 'left';
    case 'top',    pos = [p(1)-10 p(2)-50 p(1)+10 p(2)-30]; ori = 'up';
    case 'bottom', pos = [p(1)-10 p(2)+30 p(1)+10 p(2)+50]; ori = 'down';
end
add_block('nesl_utility/Connection Label',[sys '/' n],'Label',txt, ...
    'Orientation',ori,'Position',pos,'ShowName','off');
ph = get_param([sys '/' n],'PortHandles');
add_line(sys, port, ph.LConn(1), 'autorouting','smart');
end


function attachGoto(sys, port, tag)
p = get_param(port,'Position');
n = freeName(sys, ['Goto ' tag]);
add_block('simulink/Signal Routing/Goto',[sys '/' n],'GotoTag',tag, ...
    'TagVisibility','local','Position',[p(1)+40 p(2)-10 p(1)+150 p(2)+10],'ShowName','off');
ph = get_param([sys '/' n],'PortHandles');
add_line(sys, port, ph.Inport(1), 'autorouting','smart');
end


function attachFrom(sys, port, tag)
p = get_param(port,'Position');
n = freeName(sys, ['From ' tag]);
add_block('simulink/Signal Routing/From',[sys '/' n],'GotoTag',tag, ...
    'Position',[p(1)-150 p(2)-10 p(1)-40 p(2)+10],'ShowName','off');
ph = get_param([sys '/' n],'PortHandles');
add_line(sys, ph.Outport(1), port, 'autorouting','smart');
end


function attachTerm(sys, port)
p = get_param(port,'Position');
n = freeName(sys, 'Unused');
add_block('simulink/Sinks/Terminator',[sys '/' n], ...
    'Position',[p(1)+40 p(2)-8 p(1)+56 p(2)+8],'ShowName','off');
ph = get_param([sys '/' n],'PortHandles');
add_line(sys, port, ph.Inport(1), 'autorouting','smart');
end


function addNote(sys, xy, txt)
note = Simulink.Annotation([sys '/note']);
note.Text = txt;
note.Position = [xy(1) xy(2)];
end


function deleteBlockLines(blk)
lh = get_param(blk,'LineHandles');
f  = fieldnames(lh);
for i = 1:numel(f)
    h = lh.(f{i}); h = h(h > 0);
    for l = h(:)', if ishandle(l), delete_line(l); end, end
end
end


function deleteDanglingLines(sys)
l = find_system(sys,'SearchDepth',1,'FindAll','on','Type','line');
for h = l(:)'
    if ishandle(h) && strcmp(get_param(h,'LineType'),'signal') && ...
            (any(get_param(h,'DstBlockHandle') < 0) || get_param(h,'SrcBlockHandle') < 0)
        delete_line(h);
    end
end
end
