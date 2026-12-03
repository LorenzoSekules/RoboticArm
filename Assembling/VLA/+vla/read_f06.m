function R = read_f06(f06, readVectors)
%VLA.READ_F06  Results of a SOL 103 f06 written by the VLA chain.
%
%   R = vla.read_f06(f06)          status, mass properties, eigenvalues, effective mass
%   R = vla.read_f06(f06, true)    + mode shapes of all printed grids
%
%   R.status : nFatal, nSingular (AUTOSPC tables), n4698 (ill-conditioning)
%   R.gpwg   : refPoint, MO (6x6 rigid-body mass matrix at the reference
%              point, tensor convention), mass, cg (from the reference point),
%              I_cg (inertia TENSOR at the CG). Nastran prints I(S) with the
%              products of inertia as +sum(m x y): converted here to the
%              tensor convention -sum(m x y), the same as MO.
%   R.freq, R.omega, R.eig : natural frequencies [Hz], [rad/s], eigenvalues
%   R.meff   : fracT, sumT, fracR, sumR (modal effective mass fractions)
%   R.vec    : id, T (grids x 3 x modes), R (grids x 3 x modes)

if nargin < 2, readVectors = false; end
txt = fileread(f06);
kEV = strfind(txt, 'R E A L   E I G E N V E C T O R   N O .');
if isempty(kEV), head = txt; else, head = txt(1:kEV(1)); end

R.status.nFatal    = numel(strfind(txt, 'FATAL MESSAGE'));
R.status.nSingular = numel(strfind(head, 'G R I D   P O I N T   S I N G U L A R I T Y   T A B L E'));
R.status.n4698     = numel(strfind(head, 'MESSAGE 4698'));
R.gpwg = parse_gpwg(head);
E = parse_eigenvalues(head);
R.freq = E.freq;  R.omega = E.omega;  R.eig = E.eig;
R.meff = parse_meffmass(head);
if readVectors, R.vec = parse_eigenvectors(txt, kEV); end
end


function g = parse_gpwg(txt)
k = strfind(txt, 'G R I D   P O I N T   W E I G H T   G E N E R A T O R');
assert(~isempty(k), 'GPWG output not found in the f06 (PARAM,GRDPNT missing?).');
blk  = txt(k(1):min(end, k(1) + 6000));
g.refPoint = str2double(regexp(blk, 'REFERENCE POINT =\s*(\d+)', 'tokens', 'once'));
rows = regexp(blk, '\*([^\*\n]+)\*', 'tokens');
num  = cellfun(@(c) sscanf(c{1}, '%f')', rows, 'UniformOutput', false);
n6   = find(cellfun(@numel, num) == 6, 6);
g.MO = vertcat(num{n6});
kS   = strfind(blk, 'I(S)');  kQ = strfind(blk, 'I(Q)');
rowsI = regexp(blk(kS(1):kQ(1)), '\*([^\*\n]+)\*', 'tokens');
IS   = cell2mat(cellfun(@(c) sscanf(c{1}, '%f')', rowsI', 'UniformOutput', false));
g.I_cg = IS.*(2*eye(3) - 1);                         % products of inertia -> tensor sign
ml = regexp(blk, '\n\s+[XYZ]\s+([-+\d.E]+)\s+([-+\d.E]+)\s+([-+\d.E]+)\s+([-+\d.E]+)', 'tokens');
ml = cellfun(@str2double, vertcat(ml{:}));           % rows X, Y, Z: mass, x-cg, y-cg, z-cg
g.mass = ml(1, 1);
g.cg   = [ml(2, 2), ml(1, 3), ml(1, 4)];
end


function E = parse_eigenvalues(txt)
k = strfind(txt, 'R E A L   E I G E N V A L U E S');
assert(~isempty(k), 'Eigenvalue table not found in the f06.');
pat = '\n\s*(\d+)\s+(\d+)\s+([-+\d.E]+)\s+([-+\d.E]+)\s+([-+\d.E]+)\s+([-+\d.E]+)\s+([-+\d.E]+)[ \t\r]*(?=\n)';
t = regexp(txt(k(1):end), pat, 'tokens');
A = cellfun(@str2double, vertcat(t{:}));
[~, iu] = unique(A(:, 1));  A = A(iu, :);
E.eig = A(:, 3);  E.omega = A(:, 4);  E.freq = A(:, 5);
end


function F = parse_meffmass(txt)
F.fracT = [];  F.sumT = [];  F.fracR = [];  F.sumR = [];
lines = regexp(txt, '\r?\n', 'split');
state = '';
for i = 1:numel(lines)
    L = lines{i};
    if contains(L, 'MODAL EFFECTIVE MASS FRACTION')
        state = 'frac?';
    elseif strcmp(state, 'frac?') && contains(L, 'TRANSLATIONAL')
        state = 'T';
    elseif strcmp(state, 'frac?') && contains(L, 'ROTATIONAL')
        state = 'R';
    elseif contains(L, 'MODAL PARTICIPATION FACTORS') || contains(L, 'MODAL EFFECTIVE MASS  ') ...
            || contains(L, 'MODAL EFFECTIVE WEIGHT') || contains(L, 'E I G E N V E C T O R')
        state = '';
    elseif any(strcmp(state, {'T', 'R'}))
        v = sscanf(L, '%f')';
        if numel(v) == 8 && v(1) == round(v(1))
            if state == 'T'
                F.fracT(v(1), :) = v([3 5 7]);  F.sumT(v(1), :) = v([4 6 8]);
            else
                F.fracR(v(1), :) = v([3 5 7]);  F.sumR(v(1), :) = v([4 6 8]);
            end
        end
    end
end
assert(~isempty(F.fracT) && ~isempty(F.fracR), 'Modal effective mass tables not found (MEFFMASS missing?).');
end


function V = parse_eigenvectors(txt, kEV)
assert(~isempty(kEV), 'No eigenvector output in the f06 (VECTOR request missing?).');
lines = splitlines(string(txt(kEV(1):end)));
lines = lines(contains(lines, "  G  "));
A = sscanf(char(strjoin(lines, newline)), '%d G %f %f %f %f %f %f', [7, Inf])';
hdr = regexp(txt(kEV(1):end), 'E I G E N V E C T O R   N O \.\s+(\d+)', 'tokens');
nModes = numel(unique(cellfun(@(c) str2double(c{1}), hdr)));   % header repeated on every page
nGrid = size(A, 1)/nModes;
assert(abs(nGrid - round(nGrid)) < 1e-9, 'Eigenvector output: %d lines for %d modes.', size(A, 1), nModes);
V.id = A(1:nGrid, 1);
assert(isequal(repmat(V.id, nModes, 1), A(:, 1)), 'Eigenvector blocks do not list the same grids.');
V.T = permute(reshape(A(:, 2:4)', 3, nGrid, nModes), [2 1 3]);
V.R = permute(reshape(A(:, 5:7)', 3, nGrid, nModes), [2 1 3]);
end
