function info = write_bdf(fem, p, bdfFile, vectorGrids)
%VLA.WRITE_BDF  Nastran deck (SOL 103) of the reflector, in the format SDTlib reads.
%
%   info = vla.write_bdf(fem, p, bdfFile)               mode shapes of ALL grids
%   info = vla.write_bdf(fem, p, bdfFile, vectorGrids)  mode shapes of these grids only
%                                                       (lighter f06, for studies)
%
% RULES FROM THE SDTlib WORKSHOP (Part II) AND Patran/boom.bdf
%   * SMALL field format (8-character fields): SDTlib reads GRID by columns.
%   * ONE and only one clamped node: SPC1 123456 on the parent node P.
%   * Case control: MEFFMASS(ALL,GRID=P)=YES  (participation factors at P)
%                   VECTOR(SORT1,REAL)=ALL     (mode shapes of every node)
%   * Bulk: PARAM,GRDPNT,P (mass properties about P), PARAM,COUPMASS,1,
%           PARAM,POST,0, EIGRL Lanczos with mass normalisation.
%   * P at the origin of the basic frame.
% With a single interface node no ASET/BSET is needed: the modes clamped at
% P, the rigid-body mass matrix at P and the participation factors are the
% Craig-Bampton model of the reflector.

if nargin < 4, vectorGrids = []; end
t = p.tile;  K = p.latch.K;
fid = fopen(bdfFile, 'w');
assert(fid > 0, 'Cannot write %s.', bdfFile);
cleaner = onCleanup(@() fclose(fid));

w = @(varargin) fprintf(fid, varargin{:});
w('$ MSC.Nastran input file written by antenna_2_fem.m on %s\n', char(datetime('now', 'Format', 'yyyy-MM-dd HH:mm')));
w('$ VLA %g m offset reflector: %d curved tiles, %d latches (1 per shared edge). Units: m, kg, s, N, Pa\n', ...
  p.optics.D_eq, fem.N, fem.nLatch);
w('$ Parent node P = grid %d (origin). Child nodes C = grids %d-%d (tile centres)\n', ...
  fem.P_gp, fem.C_gp(1), fem.C_gp(end));
w('$ Shell nodes on the %s; latch nodes at %s\n', ...
  ifelse(strcmp(p.fem.nodeSurface, 'face'), 'paraboloid = reflecting face (laminate behind, Z0 = -t)', ...
         'mid-surface of the sandwich'), ...
  ifelse(strcmp(p.fem.latchLevel, 'mid'), 'mid-thickness', 'the reflecting face'));
w('$ Normal Modes Analysis\nSOL 103\nCEND\n');
w('$ Global Case Control Data\n');
w('MEFFMASS(ALL,GRID=%d)=YES\n', fem.P_gp);
w('TITLE = VLA REFLECTOR %gM - CLAMPED AT GRID %d\n', p.optics.D_eq, fem.P_gp);
w('ECHO = NONE\n');
if ~isempty(vectorGrids)
    w('%s\n', set_card(10, vectorGrids));
end
w('SUBCASE 1\n   SUBTITLE=Default\n   METHOD = 1\n   SPC = 2\n');
if isempty(vectorGrids), w('   VECTOR(SORT1,REAL)=ALL\n'); else, w('   VECTOR(SORT1,REAL)=10\n'); end
w('BEGIN BULK\n');
w('PARAM   %s%s\n', fS('POST'), fI(0));
w('PARAM   %s%s\n', fS('COUPMASS'), fI(1));
w('PARAM   %s%s\n', fS('GRDPNT'), fI(fem.P_gp));
w('PARAM   %s%s\n', fS('PRTMAXIM'), fS('YES'));
w('PARAM   %s%s\n', fS('K6ROT'), fR(p.fem.K6ROT));
w('EIGRL   %s%s%s%s%s%s%s%s\n', fI(1), fB, fB, fI(p.analysis.nModes), fI(0), fB, fB, fS('MASS'));

w('$ Sandwich tile: back skin / honeycomb / front skin (thickness m, non-structural mass kg/m2)\n');
if isempty(fem.Z0)
    w('$ Z0 blank = -t/2: the nodes are on the mid-surface of the laminate\n');
    w('PCOMP   %s%s%s\n', fI(1), fB, fR(t.nsm));
else
    w('$ Z0 = -t: the nodes are on the front face (reflecting surface), the laminate is behind\n');
    w('PCOMP   %s%s%s\n', fI(1), fR(fem.Z0), fR(t.nsm));
end
w('        %s%s%s%s%s%s%s%s\n', fI(1), fR(t.t_skin), fR(0), fS('NO'), fI(2), fR(t.t_core), fR(0), fS('NO'));
w('        %s%s%s%s\n', fI(1), fR(t.t_skin), fR(0), fS('NO'));
w('$ MAT8 1: quasi-isotropic CFRP skin. MAT8 2: aluminium honeycomb core\n');
Gs = t.E_skin/(2*(1 + t.nu_skin));
w('MAT8    %s%s%s%s%s%s%s%s\n', fI(1), fR(t.E_skin), fR(t.E_skin), fR(t.nu_skin), fR(Gs), fR(Gs), fR(Gs), fR(t.rho_skin));
w('MAT8    %s%s%s%s%s%s%s%s\n', fI(2), fR(t.E_core), fR(t.E_core), fR(0.3), fR(t.E_core/2.6), ...
  fR(t.G_core), fR(t.G_core), fR(t.rho_core));
w('$ Latch stiffness in its local frame: x across the gap, y along the edge, z normal\n');
w('PBUSH   %s%s%s%s%s%s%s%s\n', fI(1), fS('K'), fR(K(1)), fR(K(2)), fR(K(3)), fR(K(4)), fR(K(5)), fR(K(6)));

w('$ Shell elements of the tiles\n');
for tt = 1:fem.N
    eid = fem.idStride*tt + (1:fem.neT)';
    w('CQUAD4  %8d%8d%8d%8d%8d%8d\n', [eid, ones(fem.neT, 1), reshape(fem.gridId(fem.Ql, tt), fem.neT, 4)]');
end

w('$ Latches: CBUSH between the two coincident latch nodes, RBE2 brackets, masses\n');
for e = 1:fem.nLatch
    Le = fem.latch(e);
    Bb = fem.idBase;
    w('CBUSH   %8d%8d%8d%8d%s%s%s%8d\n', 5*Bb + e, 1, Le.gA, Le.gB, fB, fB, fB, e);
    write_rbe2(fid, 6*Bb + 2*e - 1, Le.gA, Le.footA);
    write_rbe2(fid, 6*Bb + 2*e,     Le.gB, Le.footB);
    w('CONM2   %8d%8d%s%s\n', 8*Bb + 2*e - 1, Le.gA, fB, fR(p.latch.mass/2));
    w('CONM2   %8d%8d%s%s\n', 8*Bb + 2*e,     Le.gB, fB, fR(p.latch.mass/2));
end

w('$ Interface fitting: parent node P rigidly tied to the surrounding shell nodes\n');
write_rbe2(fid, 7*fem.idBase + 1, fem.P_gp, fem.hubDep);

w('$ Nodes of the Entire Model (FEM frame: origin at P, axes of the paraboloid)\n');
for tt = 1:fem.N
    for i = 1:fem.nnT
        X = fem.Xf(i, :, tt);
        w('GRID    %8d%s%s%s%s\n', fem.gridId(i, tt), fB, fR(X(1)), fR(X(2)), fR(X(3)));
    end
end
for e = 1:fem.nLatch
    X = fem.latch_xyz(e, :);
    w('GRID    %8d%s%s%s%s\n', fem.latch(e).gA, fB, fR(X(1)), fR(X(2)), fR(X(3)));
    w('GRID    %8d%s%s%s%s\n', fem.latch(e).gB, fB, fR(X(1)), fR(X(2)), fR(X(3)));
end

w('$ Loads for Load Case : Default\n');
w('SPCADD  %s%s\n', fI(2), fI(1));
w('$ Displacement Constraints of Load Set : clamped (parent node only)\n');
w('SPC1    %s%s%s\n', fI(1), fI(123456), fI(fem.P_gp));

w('$ Referenced Coordinate Frames (one per latch): origin, z axis point, x-z plane point\n');
for e = 1:fem.nLatch
    Le = fem.latch(e);  A0 = fem.latch_xyz(e, :);  B0 = A0 + Le.ez;  C0 = A0 + Le.ex;
    w('CORD2R  %8d%s%s%s%s%s%s%s\n', e, fB, fR(A0(1)), fR(A0(2)), fR(A0(3)), fR(B0(1)), fR(B0(2)), fR(B0(3)));
    w('        %s%s%s\n', fR(C0(1)), fR(C0(2)), fR(C0(3)));
end
w('ENDDATA\n');

info.file = bdfFile;
info.nGrid = fem.mesh.nGrid;  info.nQuad = fem.mesh.nQuad;
info.nCBUSH = fem.nLatch;  info.nRBE2 = 2*fem.nLatch + 1;  info.nCONM2 = 2*fem.nLatch;
end


% ------------------------------------------------------------------ small field format

function s = fI(n)
s = sprintf('%8d', n);
end


function s = fS(str)
s = sprintf('%8s', str);
end


function s = fB
s = '        ';
end


function s = fR(x)
% Real number in 8 characters with the highest precision that fits
% (Nastran forms such as 6.5+10, .0006, -12.3457, 1.-5).
if abs(x) < 1e-12, s = '      0.'; return; end
for pr = 7:-1:1
    t = sprintf('%.*g', pr, x);
    k = find(t == 'e', 1);
    if isempty(k), man = t; ex = '';
    else, man = t(1:k-1); ex = sprintf('%+d', str2double(t(k+1:end)));
    end
    if ~any(man == '.'), man = [man '.']; end                                 %#ok<AGROW>
    if strncmp(man, '0.', 2), man = man(2:end); elseif strncmp(man, '-0.', 3), man = ['-' man(3:end)]; end
    t = [man ex];
    if numel(t) <= 8, break; end
end
s = sprintf('%8s', t);
end


function write_rbe2(fid, eid, gn, gm)
% RBE2 with all 6 DOF: 5 dependent grids on the first line, 8 per continuation.
fprintf(fid, 'RBE2    %8d%8d%8d', eid, gn, 123456);
n1 = min(5, numel(gm));
fprintf(fid, '%8d', gm(1:n1));  fprintf(fid, '\n');
gm = gm(n1+1:end);
while ~isempty(gm)
    n1 = min(8, numel(gm));
    fprintf(fid, '        ');  fprintf(fid, '%8d', gm(1:n1));  fprintf(fid, '\n');
    gm = gm(n1+1:end);
end
end


function s = set_card(id, g)
% Case-control SET with ranges ("SET 10 = 1 THRU 91, 1001"), lines <= 72 characters.
g = unique(g(:))';
parts = {};
i = 1;
while i <= numel(g)
    j = i;
    while j < numel(g) && g(j+1) == g(j) + 1, j = j + 1; end
    if j > i, parts{end+1} = sprintf('%d THRU %d', g(i), g(j)); else, parts{end+1} = sprintf('%d', g(i)); end %#ok<AGROW>
    i = j + 1;
end
s = sprintf('SET %d = %s', id, parts{1});
line = s;  s = '';
for q = 2:numel(parts)
    if numel(line) + numel(parts{q}) + 2 > 70
        s = [s line ',' newline]; line = ['   ' parts{q}];                    %#ok<AGROW>
    else
        line = [line ', ' parts{q}];                                         %#ok<AGROW>
    end
end
s = [s line];
end


function out = ifelse(c, a, b)
if c, out = a; else, out = b; end
end
