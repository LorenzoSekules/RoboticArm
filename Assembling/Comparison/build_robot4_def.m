function build_robot4_def()
% BUILD_ROBOT4_DEF  Creates Comparison/Robot4_SDT_def.slx from Robot4_SDT.slx with the
% tile latches on the tile edges: same latch layout as Robot3_SIMSCAPE_def
% (build_robot3_def) and Time Simulation/Def/RobotLPV_def.
%
% Robot4_SDT is never modified: it is copied and the copy is edited, so this
% function can be re-run whenever the original model changes.
%
% Robot4_SDT (SDT two-input two-output blocks: motions m in, wrenches W out):
% when tile k is placed (variant 'Depose', TileK_Placement == 3) a 6-DOF
% spring-damper (Force / Torque, K/C_tile_*) ties the tile point P1 (centre of the
% bottom face) to the slot point, obtained from the antenna endpoint by the
% 'massless connection body' (OP1 = [0;0;0], OP2 = c_k). For the outer tiles 2..7
% the slot point is in the void ("in the air").
%
% Robot4_SDT_def (only the latch position changes):
%  - Tile 1: unchanged, its Depose ties it to the antenna (support).
%  - One latch per shared edge, at the edge midpoint and mid-thickness of the
%    tiles: 12 latches, pairs (1,2..7), (2,3),(3,4),(4,5),(5,6),(6,7),(2,7).
%    Latch (a,b), a < b, is in the Depose variant of tile b (the tile placed later):
%    'Latch Ta-Tb' = massless connection body from P1 of tile b to its edge point
%    (OP1 = [0;0;-Tile_z/2], OP2 = (c_a-c_b)/2 from the tile centre) + the old spring
%    (same Force / Torque blocks, K/C_tile_*) on the relative motion of the edge
%    points of b and a, active when tile a is placed too (gain
%    double(Tile_a_Placement == 3)). The force goes to tile b (W_T1), the reaction
%    to tile a (W_Latch Ta). The Depose of tiles 2..7 no longer loads the antenna (W_A = 0).
%  - States: every placed tile k measures the motion of its P1 relative to its
%    slot frame on the antenna ('m_rel' = [acc; vel; pos], 'Motion relative to
%    slot' in Depose: the same 12 integrator states per tile as the old Depose;
%    tile 1: its old Depose). The latches use the difference of these relative
%    motions at the shared edge (the rigid motion of the antenna cancels) and add
%    no states. Integrating the relative acceleration in every latch instead would
%    make the states of closed chains of latches (e.g. 1-2-3) redundant:
%    uncontrollable closed-loop poles at 0 that no controller can move.
%  - Tile a gives the relative motion of its edge point towards the later tile b
%    ('m_Edge Tb', massless connection body from its P1, fed by 'm_rel') and takes
%    the reaction there ('W_Edge Tb'), added to the wrench on its P1 ('W at P1').
%  - Tile b gets the ports 'm_Latch Ta' / 'W_Latch Ta' (Tile subsystem, Variant Subsystem and its
%    three choices; Grab and Starting Position ignore the motion and give zero).
%  - In 'Tiles' the signals go through local Goto/From 'mE_ab' (motion of the edge
%    of tile a towards b) and 'WE_ab' (reaction on it).
% Everything else (arm, boom, satellite, Grab / Starting Position, data) is unchanged.
% Workspace: the same as Robot4_SDT (Data_sat_Nominal).

cmpDir = fileparts(mfilename('fullpath'));
src = fullfile(cmpDir,'Robot4_SDT.slx');
mdl = 'Robot4_SDT_def';
dst = fullfile(cmpDir,[mdl '.slx']);

if bdIsLoaded(mdl), close_system(mdl,0); end
copyfile(src,dst,'f');
fileattrib(dst,'+w');
load_system(dst);
load_system('simulink');
MF = {'MatchFilter', @Simulink.match.allVariants};    % look inside inactive variants too

%% Geometry: slot centres in the antenna frame = tile centres
cStr = {'[0 0 0]','[0 -sqrt(3) 0]','[-1.5 -sqrt(3)/2 0]','[-1.5 +sqrt(3)/2 0]', ...
        '[0 sqrt(3) 0]','[1.5 +sqrt(3)/2 0]','[1.5 -sqrt(3)/2 0]'};
c  = cell2mat(cellfun(@str2num,cStr(:),'uni',0));
ts = [mdl '/Tiles'];
for k = 2:7   % consistency with the slot points of the model
    cb = sprintf('%s/Tile%d/Variant Subsystem/Depose/massless connection body',ts,k);
    v  = str2num(get_param(cb,'OP2')); %#ok<ST2NM>
    if norm(v(:).' - c(k,:)) > 1e-12, error('build_robot4_def: slot %d differs from the model.',k); end
end
E = [1 2;1 3;1 4;1 5;1 6;1 7;2 3;3 4;4 5;5 6;6 7;2 7];
if any(abs(vecnorm(c(E(:,1),:) - c(E(:,2),:),2,2) - sqrt(3)) > 1e-12)
    error('build_robot4_def: latch pairs are not neighbours.');
end
CB = sprintf('%s/Tile2/Variant Subsystem/Depose/massless connection body',ts);   % sources
FO = sprintf('%s/Tile2/Variant Subsystem/Depose/Force',ts);
TO = sprintf('%s/Tile2/Variant Subsystem/Depose/Torque',ts);
P1 = '[0;0;-Tile_z/2]';                                  % P1 of the tile body (bottom face)

%% 1) templates (in Tiles, removed at the end)
tpl = [ts '/Latch template'];
makeLatchTemplate(tpl, CB, FO, TO, P1);
tps = [ts '/Slot reference template'];
makeSlotRefTemplate(tps, CB);

%% 1b) tiles 1..6: motion of P1 relative to the slot frame ('m_rel') out of the
% Variant Subsystem (Depose; zero in Grab / Starting Position). Tile 1: the
% relative acceleration, velocity and position its old Depose already computes.
for a = 1:6
    vs = sprintf('%s/Tile%d/Variant Subsystem',ts,a);
    add_block('simulink/Sinks/Out1',[vs '/m_rel'],'Position',[600 600 630 614]);
    ch = find_system(vs,MF{:},'SearchDepth',1,'BlockType','SubSystem');
    ch = ch(~strcmp(ch,vs));
    for j = 1:numel(ch)
        add_block('simulink/Sinks/Out1',[ch{j} '/m_rel'],'Position',[900 700 930 714]);
        if ~strcmp(get_param(ch{j},'Name'),'Depose')
            add_block('simulink/Sources/Constant',[ch{j} '/m_rel zero'],'Value','zeros(18,1)', ...
                'Position',[780 697 840 717]);
            add_line(ch{j},'m_rel zero/1','m_rel/1');
        elseif a == 1
            add_block('simulink/Signal Routing/Mux',[ch{j} '/acc vel pos rel'],'Inputs','3', ...
                'Position',[820 660 825 740]);
            add_line(ch{j},'Demux1/1','acc vel pos rel/1','autorouting','smart');
            add_line(ch{j},'Integrator/1','acc vel pos rel/2','autorouting','smart');
            add_line(ch{j},'Integrator1/1','acc vel pos rel/3','autorouting','smart');
            add_line(ch{j},'acc vel pos rel/1','m_rel/1','autorouting','smart');
        end
    end
end

%% 2) tiles 1..6: edge points towards the later tiles
for a = 1:6
    tk = sprintf('%s/Tile%d',ts,a);
    hi = E(E(:,1)==a,2).';
    pT = get_param([tk '/Tile'],'Position');
    pV = get_param([tk '/Variant Subsystem'],'Position');
    % wrench on P1 = Depose / Grab / Starting Position + reactions of the latches
    sw = [tk '/W at P1'];
    add_block('simulink/Math Operations/Sum',sw,'Inputs',repmat('+',1,1+numel(hi)), ...
        'Position',[pT(1)-90 pT(2)+20 pT(1)-60 pT(2)+60+20*numel(hi)]);
    delete_line(tk,'Variant Subsystem/3','Tile/1');           % W_T1 -> Tile
    add_line(tk,'Variant Subsystem/3','W at P1/1','autorouting','smart');
    add_line(tk,'W at P1/1','Tile/1','autorouting','smart');
    for i = 1:numel(hi)
        b  = hi(i);
        y  = pT(4) + 80 + 110*(i-1);
        ce = sprintf('%s/Edge T%d',tk,b);
        add_block(CB, ce, 'Position',[pT(1) y pT(1)+200 y+70]);
        set_param(ce,'OP1',P1,'OP2',sprintf('(%s - %s)/2',cStr{b},cStr{a}));
        add_block('simulink/Sources/In1',sprintf('%s/W_Edge T%d',tk,b), ...
            'Position',[pT(1)-200 y+45 pT(1)-170 y+59]);
        add_block('simulink/Sinks/Out1',sprintf('%s/m_Edge T%d',tk,b), ...
            'Position',[pT(3)+150 y+45 pT(3)+180 y+59]);
        add_line(tk,sprintf('Variant Subsystem/%s',get_param([tk '/Variant Subsystem/m_rel'],'Port')), ...
            sprintf('Edge T%d/1',b),'autorouting','smart');                          % m_rel of P1
        add_line(tk,sprintf('W_Edge T%d/1',b),sprintf('Edge T%d/2',b),'autorouting','smart');
        add_line(tk,sprintf('Edge T%d/1',b),sprintf('W at P1/%d',i+1),'autorouting','smart');
        add_line(tk,sprintf('Edge T%d/2',b),sprintf('m_Edge T%d/1',b),'autorouting','smart');
    end
end

%% 3) tiles 2..7: latches in the Depose variant
for b = 2:7
    tk  = sprintf('%s/Tile%d',ts,b);
    vs  = [tk '/Variant Subsystem'];
    dep = [vs '/Depose'];
    lo  = sort(E(E(:,2)==b,1)).';
    ch  = find_system(vs,MF{:},'SearchDepth',1,'BlockType','SubSystem');
    ch  = ch(~strcmp(ch,vs));
    pV  = get_param(vs,'Position');
    for i = 1:numel(lo)
        a = lo(i);
        mi = sprintf('m_Latch T%d',a); wo = sprintf('W_Latch T%d',a);
        y  = pV(4) + 40 + 50*(i-1);
        add_block('simulink/Sources/In1',[tk '/' mi],'Position',[pV(1)-150 y pV(1)-120 y+14]);
        add_block('simulink/Sinks/Out1',[tk '/' wo],'Position',[pV(3)+170 y pV(3)+200 y+14]);
        add_block('simulink/Sources/In1',[vs '/' mi],'Position',[40 400+40*i 70 414+40*i]);
        add_block('simulink/Sinks/Out1',[vs '/' wo],'Position',[600 400+40*i 630 414+40*i]);
        for j = 1:numel(ch)
            add_block('simulink/Sources/In1',[ch{j} '/' mi],'Position',[40 600+60*i 70 614+60*i]);
            add_block('simulink/Sinks/Out1',[ch{j} '/' wo],'Position',[900 600+60*i 930 614+60*i]);
            if ~strcmp(get_param(ch{j},'Name'),'Depose')     % Grab / Starting Position
                add_block('simulink/Sinks/Terminator',[ch{j} '/' mi ' unused'], ...
                    'Position',[120 600+60*i 140 614+60*i]);
                add_block('simulink/Sources/Constant',[ch{j} '/' wo ' zero'],'Value','zeros(6,1)', ...
                    'Position',[780 597+60*i 840 617+60*i]);
                add_line(ch{j},[mi '/1'],[mi ' unused/1']);
                add_line(ch{j},[wo ' zero/1'],[wo '/1']);
            end
        end
        add_line(tk,[mi '/1'],sprintf('Variant Subsystem/%s',get_param([vs '/' mi],'Port')),'autorouting','smart');
        add_line(tk,sprintf('Variant Subsystem/%s',get_param([vs '/' wo],'Port')),[wo '/1'],'autorouting','smart');
    end

    % keep W_T2 -> 6x6 DCM straight (the Variant Subsystem ports moved)
    phV = get_param(vs,'PortHandles');
    pW2 = get_param(phV.Outport(str2double(get_param([vs '/W_T2'],'Port'))),'Position');
    d6  = [tk '/6x6 DCM'];
    phD = get_param(d6,'PortHandles'); pIn = get_param(phD.Inport(1),'Position');
    set_param(d6,'Position',get_param(d6,'Position') + [0 1 0 1]*(pW2(2) - pIn(2)));
    alignIO(vs, {'Inport','Outport'});      % tile ports in front of the Variant Subsystem ports

    % new Depose content: motion relative to the slot frame + latches;
    % container, EE and P2 not used, no load on the antenna
    blk = find_system(dep,MF{:},'SearchDepth',1,'Type','block');
    blk = blk(~strcmp(blk,dep));
    isIO = ismember(get_param(blk,'BlockType'),{'Inport','Outport'});
    L = find_system(dep,MF{:},'SearchDepth',1,'FindAll','on','Type','line');
    for h = L(:)', if ishandle(h), delete_line(h); end, end
    for i = find(~isIO(:))', delete_block(blk{i}); end
    set_param([dep '/m_A'],'Position',[40 90 70 104]);
    for p = {'m_C','m_T2','m_EE'}
        q = find(strcmp({'m_C','m_T2','m_EE'},p{1}));
        set_param([dep '/' p{1}],'Position',[40 90+50*q 70 104+50*q]);
        pp = get_param([dep '/' p{1}],'Position');
        add_block('simulink/Sinks/Terminator',[dep '/' p{1} ' unused'],'Position',[pp(3)+40 pp(2) pp(3)+60 pp(4)]);
        add_line(dep,[p{1} '/1'],[p{1} ' unused/1']);
    end
    sr = [dep '/Motion relative to slot'];
    add_block(tps, sr, 'Position',[180 300 330 360]);
    set_param([sr '/Slot point'],'OP2',cStr{b});
    add_line(dep,'m_A/1','Motion relative to slot/1','autorouting','smart');
    add_line(dep,'m_T1/1','Motion relative to slot/2','autorouting','smart');
    if getSimulinkBlockHandle([dep '/m_rel']) ~= -1             % tiles 2..6: for the later tiles
        set_param([dep '/m_rel'],'Position',[900 250 930 264]);
        add_line(dep,'Motion relative to slot/1','m_rel/1','autorouting','smart');
    end
    for p = {'W_A','W_C','W_T2','W_EE'}
        q = find(strcmp({'W_A','W_C','W_T2','W_EE'},p{1}));
        set_param([dep '/' p{1}],'Position',[900 40+50*q 930 54+50*q]);
        add_block('simulink/Sources/Constant',[dep '/' p{1} ' zero'],'Value','zeros(6,1)', ...
            'Position',[780 37+50*q 840 57+50*q]);
        add_line(dep,[p{1} ' zero/1'],[p{1} '/1']);
    end
    set_param([dep '/m_T1'],'Position',[40 330 70 344]);
    set_param([dep '/W_T1'],'Position',[900 330 930 344]);
    % (a Sum with ONE input would add up the 6 components of the wrench: with a
    %  single latch the latch output goes straight to W_T1)
    if numel(lo) > 1
        st = [dep '/W on tile ' num2str(b)];
        add_block('simulink/Math Operations/Sum',st,'Inputs',repmat('+',1,numel(lo)), ...
            'Position',[800 300 820 300+40*numel(lo)]);
        add_line(dep,[get_param(st,'Name') '/1'],'W_T1/1');
    end
    for i = 1:numel(lo)
        a  = lo(i);
        y  = 400 + 150*(i-1);
        lt = sprintf('Latch T%d-T%d',a,b);
        add_block(tpl,[dep '/' lt],'Position',[400 y 600 y+90]);
        set_param([dep '/' lt '/Edge point'],'OP2',sprintf('(%s - %s)/2',cStr{a},cStr{b}));
        set_param([dep '/' lt '/gate'],'Gain',sprintf('double(Tile%d_Placement == 3)',a));
        set_param(sprintf('%s/m_Latch T%d',dep,a),'Position',[40 y+20 70 y+34]);
        set_param(sprintf('%s/W_Latch T%d',dep,a),'Position',[900 y+60 930 y+74]);
        add_line(dep,sprintf('m_Latch T%d/1',a),[lt '/1'],'autorouting','smart');
        add_line(dep,'Motion relative to slot/1',[lt '/2'],'autorouting','smart');
        if numel(lo) > 1
            add_line(dep,[lt '/1'],sprintf('%s/%d',get_param(st,'Name'),i),'autorouting','smart');
        else
            add_line(dep,[lt '/1'],'W_T1/1','autorouting','smart');
        end
        add_line(dep,[lt '/2'],sprintf('W_Latch T%d/1',a),'autorouting','smart');
    end
    addNote(dep,[300 20], sprintf(['DEPOSE of tile %d: latches on the shared edges with the tiles placed before\n' ...
        '(edge midpoint, mid-thickness). Each latch is the old spring-damper (Force / Torque, K/C_tile_*)\n' ...
        'on the relative motion of the two edge points, active when the other tile is placed too.\n' ...
        'Motions are measured relative to the slot frames of the antenna (Motion relative to slot: the\n' ...
        'only states, 12 per tile, as the old Depose); the slot frame carries no load (W_A = 0).\n' ...
        'Force on this tile -> W_T1, reaction on tile a -> W_Latch Ta.'], b));
end
delete_block(tpl);
delete_block(tps);

%% 4) Tiles: taller blocks, connections through local Goto/From
for k = 1:7
    tk = sprintf('%s/Tile%d',ts,k);
    p  = get_param(tk,'Position');
    if k == 1, set_param(tk,'Position',[p(1) p(2) p(3) p(2)+270]); end
end
for k = 1:7   % existing From/Goto of ports 1..3 back in front of their (moved) ports
    alignIO(sprintf('%s/Tile%d',ts,k));
end
for e = 1:size(E,1)
    a = E(e,1); b = E(e,2);
    ta = sprintf('%s/Tile%d',ts,a); tb = sprintf('%s/Tile%d',ts,b);
    attachGoto(ts, outPort(ta, sprintf('m_Edge T%d',b)), sprintf('mE_%d%d',a,b));
    attachFrom(ts, inPort(tb, sprintf('m_Latch T%d',a)), sprintf('mE_%d%d',a,b));
    attachGoto(ts, outPort(tb, sprintf('W_Latch T%d',a)), sprintf('WE_%d%d',a,b));
    attachFrom(ts, inPort(ta, sprintf('W_Edge T%d',b)), sprintf('WE_%d%d',a,b));
end
addNote(ts,[600 120], sprintf(['LATCHES on the tile edges (Robot4_SDT_def):\n' ...
    'mE_ab = motion of the edge point of tile a towards tile b,  WE_ab = reaction of the latch on it.\n' ...
    'The latch itself is in the Depose variant of tile b. Only Tile1 loads the antenna.']));

note = Simulink.Annotation([mdl '/note']);
note.Text = sprintf(['Robot4_SDT_def (built by Comparison/build_robot4_def.m from Robot4_SDT.slx):\n' ...
    'same model, tile latches on the shared edges (Tiles/TileK/Variant Subsystem/Depose).']);
note.Position = [-200 -150];
save_system(mdl);
close_system(mdl,0);
fprintf('build_robot4_def: %s written.\n',dst);
end


function makeLatchTemplate(tpl, CB, FO, TO, P1)
% Latch between the edge point of tile a (motion in, reaction out) and tile b:
%   in 1  m_edge Ta : motion of the edge point of tile a, relative to the slot frames (18)
%   in 2  m_rel     : motion of P1 of tile b relative to its slot frame (18)
%   out 1 W_T1      : wrench of the latch on tile b, at P1 (6)
%   out 2 W_edge Ta : reaction on the edge point of tile a (6)
% Both motions are relative to frames rigidly attached to the antenna, so their
% difference at the shared edge point is the relative motion of the two tiles.
add_block('simulink/Ports & Subsystems/Subsystem',tpl,'Position',[1200 0 1400 90]);
delete_line(tpl,'In1/1','Out1/1');
set_param([tpl '/In1'],'Name','m_edge Ta','Position',[40 160 70 174]);
set_param([tpl '/Out1'],'Name','W_T1','Position',[1300 60 1330 74]);
add_block('simulink/Sources/In1',[tpl '/m_rel'],'Position',[40 60 70 74]);
add_block('simulink/Sinks/Out1',[tpl '/W_edge Ta'],'Position',[1300 300 1330 314]);
B = @(lib,name,pos,varargin) add_block(lib,[tpl '/' name],'Position',pos,varargin{:});
B(CB,'Edge point',[140 40 340 110]);
set_param([tpl '/Edge point'],'OP1',P1);                  % OP2 set per latch
B('simulink/Math Operations/Sum','relative motion',[420 70 440 160],'Inputs','+-');
% The motion vectors are [acceleration; velocity; position] (6+6+6), relative
% to the slot frames (integrated once per tile in 'Motion relative to slot'):
% the latch takes the relative velocity and position directly and adds no
% states. (Integrating the relative acceleration in every latch, as the old
% Depose does, would make the states of closed chains of latches redundant:
% uncontrollable closed-loop poles at 0 that no controller can move.)
B('simulink/Signal Routing/Demux','acc vel pos',[480 90 485 150],'Outputs','[6 6 6]');
B('simulink/Sinks/Terminator','unused acc',[520 85 540 105]);
B('simulink/Signal Routing/Demux','v w',[680 140 685 190],'Outputs','[3 3]');
B('simulink/Signal Routing/Demux','p EA',[680 60 685 110],'Outputs','[3 3]');
add_block(FO,[tpl '/Force'],'Position',[740 50 840 100]);
add_block(TO,[tpl '/Torque'],'Position',[740 140 840 190]);
B('simulink/Signal Routing/Mux','F T',[880 60 885 190],'Inputs','2');
B('simulink/Math Operations/Gain','gate',[920 110 980 140],'Gain','1');   % set per latch
B('simulink/Math Operations/Gain','reaction',[1100 290 1150 320],'Gain','-1');
L = @(a,b) add_line(tpl,a,b,'autorouting','smart');
L('m_rel/1','Edge point/1');
L('Edge point/2','relative motion/1');        % edge point of tile b ...
L('m_edge Ta/1','relative motion/2');         % ... minus edge point of tile a
L('relative motion/1','acc vel pos/1');
L('acc vel pos/1','unused acc/1');
L('acc vel pos/2','v w/1');                   % relative velocity
L('acc vel pos/3','p EA/1');                  % relative position / small rotation
L('p EA/1','Force/1');  L('v w/1','Force/2');
L('p EA/2','Torque/1'); L('v w/2','Torque/2');
L('Force/1','F T/1');   L('Torque/1','F T/2');
L('F T/1','gate/1');
L('gate/1','Edge point/2');                   % force on tile b at its edge point
L('Edge point/1','W_T1/1');                   % ... carried to P1 of tile b
L('gate/1','reaction/1');
L('reaction/1','W_edge Ta/1');                % reaction on the edge point of tile a
end


function makeSlotRefTemplate(tps, CB)
% Motion of P1 of a placed tile relative to its slot frame on the antenna
% (the measurement part of the old Depose, without its spring):
%   in 1  m_A   : motion of the antenna endpoint (18)
%   in 2  m_T1  : motion of P1 of the tile (18)
%   out 1 m_rel : [acc; vel; pos] of P1 relative to the slot frame (18)
% The slot frame (massless connection body, OP2 = slot centre, set per tile)
% carries no load. 12 states per tile: the relative velocity and position.
add_block('simulink/Ports & Subsystems/Subsystem',tps,'Position',[1200 200 1400 260]);
delete_line(tps,'In1/1','Out1/1');
set_param([tps '/In1'],'Name','m_A','Position',[40 60 70 74]);
set_param([tps '/Out1'],'Name','m_rel','Position',[1000 130 1030 144]);
add_block('simulink/Sources/In1',[tps '/m_T1'],'Position',[40 200 70 214]);
B = @(lib,name,pos,varargin) add_block(lib,[tps '/' name],'Position',pos,varargin{:});
B(CB,'Slot point',[140 40 340 110]);                       % OP1 = [0;0;0], OP2 per tile
B('simulink/Sources/Constant','no load on the antenna',[40 120 100 140],'Value','zeros(6,1)');
B('simulink/Sinks/Terminator','antenna load (zero)',[400 45 420 65]);
B('simulink/Math Operations/Sum','tile - slot',[420 100 440 220],'Inputs','+-');
B('simulink/Signal Routing/Demux','acc vel pos',[490 130 495 190],'Outputs','[6 6 6]');
B('simulink/Sinks/Terminator','unused vel',[540 155 560 175]);
B('simulink/Sinks/Terminator','unused pos',[540 185 560 205]);
B('simulink/Continuous/Integrator','velocity',[600 120 630 150]);
B('simulink/Continuous/Integrator','position',[680 120 710 150]);
B('simulink/Signal Routing/Mux','acc vel pos rel',[860 90 865 190],'Inputs','3');
L = @(a,b) add_line(tps,a,b,'autorouting','smart');
L('m_A/1','Slot point/1');
L('no load on the antenna/1','Slot point/2');
L('Slot point/1','antenna load (zero)/1');
L('m_T1/1','tile - slot/1');
L('Slot point/2','tile - slot/2');
L('tile - slot/1','acc vel pos/1');
L('acc vel pos/1','velocity/1');
L('acc vel pos/2','unused vel/1');
L('acc vel pos/3','unused pos/1');
L('velocity/1','position/1');
L('acc vel pos/1','acc vel pos rel/1');
L('velocity/1','acc vel pos rel/2');
L('position/1','acc vel pos rel/3');
L('acc vel pos rel/1','m_rel/1');
end


function n = inPort(blk, name)
n = str2double(get_param([blk '/' name],'Port'));
ph = get_param(blk,'PortHandles'); n = ph.Inport(n);
end


function n = outPort(blk, name)
n = str2double(get_param([blk '/' name],'Port'));
ph = get_param(blk,'PortHandles'); n = ph.Outport(n);
end


function alignIO(blk, types)
% move the blocks of the given types (default From / Goto) wired to 'blk' in
% front of its ports
if nargin < 2, types = {'From','Goto'}; end
ph = get_param(blk,'PortHandles');
for h = [ph.Inport ph.Outport]
    l = get_param(h,'Line');
    if l < 0, continue; end
    if strcmp(get_param(h,'PortType'),'inport'), o = get_param(l,'SrcBlockHandle');
    else, o = get_param(l,'DstBlockHandle'); o = o(1); end
    if ~any(strcmp(get_param(o,'BlockType'),types)), continue; end
    p = get_param(h,'Position'); q = get_param(o,'Position'); hgt = q(4) - q(2);
    set_param(o,'Position',[q(1) p(2)-hgt/2 q(3) p(2)+hgt/2]);
end
end


function n = freeName(sys, base)
n = base; i = 1;
while getSimulinkBlockHandle([sys '/' n]) ~= -1
    i = i + 1; n = sprintf('%s %d', base, i);
end
end


function attachGoto(sys, port, tag)
p = get_param(port,'Position');
n = freeName(sys, ['Goto ' tag]);
add_block('simulink/Signal Routing/Goto',[sys '/' n],'GotoTag',tag, ...
    'TagVisibility','local','Position',[p(1)+40 p(2)-8 p(1)+130 p(2)+8],'ShowName','off');
ph = get_param([sys '/' n],'PortHandles');
add_line(sys, port, ph.Inport(1), 'autorouting','smart');
end


function attachFrom(sys, port, tag)
p = get_param(port,'Position');
n = freeName(sys, ['From ' tag]);
add_block('simulink/Signal Routing/From',[sys '/' n],'GotoTag',tag, ...
    'Position',[p(1)-130 p(2)-8 p(1)-40 p(2)+8],'ShowName','off');
ph = get_param([sys '/' n],'PortHandles');
add_line(sys, ph.Outport(1), port, 'autorouting','smart');
end


function addNote(sys, xy, txt)
note = Simulink.Annotation([sys '/note']);
note.Text = txt;
note.Position = [xy(1) xy(2)];
end
