function build_robot3_def()
% BUILD_ROBOT3_DEF  Creates Comparison/Robot3_SIMSCAPE_def.slx from Robot3_SIMSCAPE.slx
% with the tile latches on the tile edges (same layout as Time Simulation/Def/RobotLPV_def).
%
% Robot3_SIMSCAPE is never modified: it is copied and the copy is edited, so this
% function can be re-run whenever the original model changes.
%
% Robot3_SIMSCAPE: when tile k is placed (variant 'Depose', TileK_Placement == 3) a
% 6-DOF spring-damper ties the tile frame to its slot frame 'Rigid Transform k', a
% point rigidly attached to the antenna support. For the outer tiles 2..7 that point
% is in the void ("in the air").
%
% Robot3_SIMSCAPE_def (only the latch position changes):
%  - Tile 1: unchanged, its Depose ties it to the antenna support (brick).
%  - One latch per shared edge, at the edge midpoint (mid-thickness of the tiles):
%    12 latches, pairs (1,2..7), (2,3),(3,4),(4,5),(5,6),(6,7),(2,7).
%    Latch (a,b), a < b, is in the Depose variant of tile b (the tile placed later):
%    'Latch Ta-Tb' is the old Depose content (same 6-DOF joint, sensing and force law
%    K/C_tile_*) between the edge frame of tile a (base) and the edge frame of tile b
%    (follower), with gate (Tile_a_Placement == 3): it acts only when tile a is
%    placed too. The Depose of tiles 2..7 no longer uses the slot frame.
%  - Tile a exposes the frames of its edges towards the later tiles (Rigid Transform
%    'Edge frame Tb' from the tile frame + Connection Port 'Edge Tb'). The tile frame
%    used by Depose is F1, on the bottom surface, so the edge frames are offset by
%    (c_b - c_a)/2 in plane and Tile_z/2 upwards (mid-thickness); tile b gets the
%    ports 'Latch Ta' (Tile subsystem, Variant Subsystem and its three choices; only
%    Depose uses them). In 'Tiles' they are joined through Simscape Connection Labels
%    'Latch_ab'.
% Everything else (arm, satellite, Grab / Starting Position variants, slot frames,
% data) is unchanged. Workspace: the same as Robot3_SIMSCAPE (Data_sat_Nominal).

cmpDir = fileparts(mfilename('fullpath'));
src = fullfile(cmpDir,'Robot3_SIMSCAPE.slx');
mdl = 'Robot3_SIMSCAPE_def';
dst = fullfile(cmpDir,[mdl '.slx']);

if bdIsLoaded(mdl), close_system(mdl,0); end
copyfile(src,dst,'f');
fileattrib(dst,'+w');
load_system(dst);
load_system('simulink'); load_system('sm_lib'); load_system('nesl_utility');
RT_LIB = sprintf('sm_lib/Frames and\nTransforms/Rigid\nTransform');
CP_LIB = 'nesl_utility/Connection Port';
MF = {'MatchFilter', @Simulink.match.allVariants};    % look inside inactive variants too

%% Geometry: slot centres in the antenna frame = tile centres
cStr = {'[0 0 0]','[0 -sqrt(3) 0]','[-1.5 -sqrt(3)/2 0]','[-1.5 +sqrt(3)/2 0]', ...
        '[0 sqrt(3) 0]','[1.5 +sqrt(3)/2 0]','[1.5 -sqrt(3)/2 0]'};
c  = cell2mat(cellfun(@str2num,cStr(:),'uni',0));
ts = [mdl '/Tiles'];
for k = 2:7   % consistency with the slot frames of the model
    v = str2num(get_param(sprintf('%s/Rigid\nTransform%d',ts,k),'TranslationCartesianOffset')); %#ok<ST2NM>
    if norm(v - c(k,:)) > 1e-12, error('build_robot3_def: slot %d differs from the model.',k); end
end
E = [1 2;1 3;1 4;1 5;1 6;1 7;2 3;3 4;4 5;5 6;6 7;2 7];
if any(abs(vecnorm(c(E(:,1),:) - c(E(:,2),:),2,2) - sqrt(3)) > 1e-12)
    error('build_robot3_def: latch pairs are not neighbours.');
end

%% 1) Tiles: taller blocks (room for the new ports), slot frames aligned
for k = 1:7
    tk = sprintf('%s/Tile%d',ts,k);
    p  = get_param(tk,'Position');
    set_param(tk,'Position',[p(1) p(2) p(3) p(2)+150+30*(k==1)]);
end

%% 2) edge frames of each tile towards the later tiles
for a = 1:6
    tk  = sprintf('%s/Tile%d',ts,a);
    pR  = tileFramePort(tk, MF);                     % tile frame used by Depose
    pS  = get_param([tk '/Tile'],'Position');
    hi  = E(E(:,1)==a,2).';
    for i = 1:numel(hi)
        b  = hi(i);
        y  = pS(4) + 50 + 60*(i-1);
        fr = sprintf('%s/Edge frame T%d',tk,b);
        add_block(RT_LIB, fr, 'Position',[pS(1) y pS(1)+40 y+40]);
        set_param(fr,'RotationMethod','None','TranslationMethod','Cartesian', ...
            'TranslationCartesianOffset',sprintf('(%s - %s)/2 + [0 0 Tile_z/2]',cStr{b},cStr{a}), ...
            'TranslationCartesianOffsetUnits','m');
        cp = sprintf('%s/Edge T%d',tk,b);
        add_block(CP_LIB, cp, 'Side','Right','Position',[pS(1)+140 y+13 pS(1)+170 y+27]);
        phF = get_param(fr,'PortHandles');
        add_line(tk, pR, phF.LConn(1), 'autorouting','smart');
        add_line(tk, phF.RConn(1), portOf(cp), 'autorouting','smart');
    end
end

%% 3) latches in the Depose variant of the later tile
for b = 2:7
    tk  = sprintf('%s/Tile%d',ts,b);
    vs  = [tk '/Variant Subsystem'];
    dep = [vs '/Depose'];
    lo  = sort(E(E(:,2)==b,1)).';

    % ports 'Latch Ta': Tile b, Variant Subsystem, all its choices
    ch = find_system(vs,MF{:},'SearchDepth',1,'BlockType','SubSystem');
    ch = ch(~strcmp(ch,vs));
    pT = get_param([tk '/Tile'],'Position');
    for i = 1:numel(lo)
        nm = sprintf('Latch T%d',lo(i));
        y  = pT(4) + 50 + 60*(i-1);
        add_block(CP_LIB,[tk '/' nm],'Side','Right','Position',[pT(1)+400 y pT(1)+430 y+14]);
        pV = get_param(vs,'Position');
        add_block(CP_LIB,[vs '/' nm],'Side','Right','Position',[pV(3)+60 y pV(3)+90 y+14]);
        for j = 1:numel(ch)
            pc = get_param(ch{j},'Position');
            add_block(CP_LIB,[ch{j} '/' nm],'Side','Right', ...
                'Position',[pc(3)+400 300+40*i pc(3)+430 314+40*i]);
        end
        add_line(tk, portOf([tk '/' nm]), portIn(vs, nm, MF), 'autorouting','smart');
    end
    for j = 1:numel(ch)   % unused in Grab / Starting Position: park them
        if ~strcmp(get_param(ch{j},'Name'),'Depose')
            for i = 1:numel(lo)
                set_param(sprintf('%s/Latch T%d',ch{j},lo(i)),'Position',[40 400+40*i 70 414+40*i]);
            end
        end
    end

    % old Depose content (joint + sensing + force law) -> subsystem 'Latch Ta-Tb'
    blk = find_system(dep,MF{:},'SearchDepth',1,'Type','block');
    blk = blk(~strcmp(blk,dep));
    blk = blk(~strcmp(get_param(blk,'BlockType'),'PMIOPort'));
    Simulink.BlockDiagram.createSubsystem(cell2mat(get_param(blk,'Handle')));
    s0 = find_system(dep,MF{:},'SearchDepth',1,'BlockType','SubSystem');
    s0 = s0(~strcmp(s0,dep)); s0 = s0{1};
    deleteBlockLines(s0);                      % detach from Antenna / Tile1
    pin = find_system(s0,MF{:},'SearchDepth',1,'BlockType','PMIOPort');
    phJ = get_param([s0 '/6-DOF Joint'],'PortHandles');
    lnB = get_param(phJ.LConn(1),'Line');      % joint base B (was the slot frame)
    for i = 1:numel(pin)
        if get_param(portOf(pin{i}),'Line') == lnB
            set_param(pin{i},'Name','Tile a edge','Side','Left');
        else
            set_param(pin{i},'Name','Tile b edge','Side','Right');
        end
    end
    set_param(s0,'Name',sprintf('Latch T%d-T%d',lo(1),b));
    s0 = sprintf('%s/Latch T%d-T%d',dep,lo(1),b);
    for i = 2:numel(lo)
        add_block(s0, sprintf('%s/Latch T%d-T%d',dep,lo(i),b));
    end

    % wiring: Latch Ta port -> latch -> edge frame of tile b -> Tile1 (tile frame)
    pTile1 = portOf([dep '/Tile1']);
    set_param([dep '/Tile1'],'Position',[700 60 730 74]);
    pE = get_param([dep '/End Effector'],'Position');
    set_param([dep '/Antenna'],'Position',pE + [0 60 0 60]);   % unused now
    for i = 1:numel(lo)
        a  = lo(i);
        y  = 140 + 160*(i-1);
        lt = sprintf('%s/Latch T%d-T%d',dep,a,b);
        set_param(lt,'Position',[260 y 420 y+80]);
        set_param(get_param([lt '/Constant'],'Handle'),'Value',sprintf('(Tile%d_Placement == 3)',a));
        set_param(sprintf('%s/Latch T%d',dep,a),'Position',[80 y+33 110 y+47]);
        fr = sprintf('%s/Edge frame T%d',dep,a);
        add_block(RT_LIB, fr, 'Orientation','left','Position',[520 y+20 560 y+60]);
        set_param(fr,'RotationMethod','None','TranslationMethod','Cartesian', ...
            'TranslationCartesianOffset',sprintf('(%s - %s)/2 + [0 0 Tile_z/2]',cStr{a},cStr{b}), ...
            'TranslationCartesianOffsetUnits','m');
        phF = get_param(fr,'PortHandles');
        add_line(dep, portOf(sprintf('%s/Latch T%d',dep,a)), portOut(lt,'Tile a edge',MF), 'autorouting','smart');
        add_line(dep, portOut(lt,'Tile b edge',MF), phF.RConn(1), 'autorouting','smart');   % F of the edge frame
        add_line(dep, phF.LConn(1), pTile1, 'autorouting','smart');          % B on the tile frame
    end
    addNote(dep,[260 20], sprintf(['DEPOSE of tile %d: latches on the shared edges with the tiles placed before\n' ...
        '(edge midpoint, mid-thickness). Each latch is the old 6-DOF spring-damper (K/C_tile_*),\n' ...
        'active when the other tile is placed too. The slot frame (Antenna) is not used any more.'], b));
end

%% 4) Tiles: slot frames and antenna port aligned with the (moved) Antenna ports
for k = 2:7
    rt = sprintf('%s/Rigid\nTransform%d',ts,k);
    pA = get_param(portOut(sprintf('%s/Tile%d',ts,k),'Antenna',MF),'Position');
    pr = get_param(rt,'Position');
    set_param(rt,'Position',[pr(1) pA(2)-20 pr(3) pA(2)+20]);
end
hA = portOut([ts '/Tile1'],'Antenna',MF);              % Tile1 <-> antenna support
pA = get_param(hA,'Position');
pr = get_param([ts '/Antenna'],'Position');
set_param([ts '/Antenna'],'Position',[pr(1) pA(2)-7 pr(3) pA(2)+7]);
delete_line(get_param(hA,'Line'));                     % straight line, clear of the labels
add_line(ts, hA, portOf([ts '/Antenna']), 'autorouting','smart');

%% 5) Tiles: connections by name (Connection Labels 'Latch_ab')
for e = 1:size(E,1)
    a = E(e,1); b = E(e,2);
    lab = sprintf('Latch_%d%d',a,b);
    attachLabel(ts, portOut(sprintf('%s/Tile%d',ts,a), sprintf('Edge T%d',b), MF), lab);
    attachLabel(ts, portOut(sprintf('%s/Tile%d',ts,b), sprintf('Latch T%d',a), MF), lab);
end
addNote(ts,[300 120], sprintf(['LATCHES on the tile edges (Robot3_SIMSCAPE_def):\n' ...
    'Tile a port ''Edge Tb'' <-> Tile b port ''Latch Ta'' through the labels Latch_ab.\n' ...
    'The latch itself is in the Depose variant of tile b. Only Tile1 is tied to the antenna support;\n' ...
    'the slot frames Rigid Transform2..7 are no longer used by Depose.']));

note = Simulink.Annotation([mdl '/note']);
note.Text = sprintf(['Robot3_SIMSCAPE_def (built by Comparison/build_robot3_def.m from Robot3_SIMSCAPE.slx):\n' ...
    'same model, tile latches on the shared edges (Tiles/TileK/Variant Subsystem/Depose).']);
note.Position = [-200 -150];
save_system(mdl);
close_system(mdl,0);
fprintf('build_robot3_def: %s written.\n',dst);
end


function h = tileFramePort(tk, MF)
% port of the tile solid connected to the Variant Subsystem port 'Tile1'
vs = [tk '/Variant Subsystem'];
hT = portIn(vs, 'Tile1', MF);
ln = get_param(hT,'Line');
pc = get_param([tk '/Tile'],'PortHandles');
cand = [pc.LConn pc.RConn];
h = [];
for p = cand
    if get_param(p,'Line') == ln, h = p; return; end
end
if isempty(h), error('build_robot3_def: tile frame port not found in %s.', tk); end
end


function h = portIn(blk, name, MF)
% handle, on the block 'blk', of its physical port named 'name'
h = portOut(blk, name, MF);
end


function h = portOut(blk, name, MF)
p = find_system(blk,MF{:},'SearchDepth',1,'BlockType','PMIOPort');
side = get_param(p,'Side'); num = str2double(get_param(p,'Port'));
nm   = get_param(p,'Name');
i    = find(strcmp(nm,name));
if numel(i) ~= 1, error('build_robot3_def: port %s not found on %s.', name, blk); end
same = strcmp(side, side{i});
[~,ord] = sort(num(same)); idxSame = find(same); idxSame = idxSame(ord);
k  = find(idxSame == i);
ph = get_param(blk,'PortHandles');
if strcmp(side{i},'Left'), h = ph.LConn(k); else, h = ph.RConn(k); end
end


function h = portOf(portBlock)
% the connector of a Connection Port block (inside its subsystem)
ph = get_param(portBlock,'PortHandles');
h = [ph.LConn ph.RConn]; h = h(1);
end


function [p, side] = portSide(port)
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
switch side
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
