function nKept = write_compact_f06(f06In, f06Out, keepGrids)
%VLA.WRITE_COMPACT_F06  Copy of an f06 with the mode shapes of keepGrids only.
%
%   nKept = vla.write_compact_f06(f06In, f06Out, keepGrids)
%
%   WHY: SDTlib (Nastran2SDT_Nport) re-reads the whole eigenvector section
%   once per child node. With 90 children and the shapes of all ~12 000
%   grids the import takes ~25 min, at every compilation of a Simulink model.
%   SDTlib only needs the rows of P and of the C nodes: this copy drops the
%   other eigenvector rows and the pages left empty, and keeps everything
%   else (mass properties, eigenvalues, effective masses, participation
%   factors). Verified on the 30 m reflector: imported data bit-identical,
%   import ~20 s.

L   = readlines(f06In);
tok = regexp(L, '^\s+(\d+)\s+G\s+[-+\d.E ]+$', 'tokens', 'once');    % "  1001  G  t1 ... r3"
isEV = ~cellfun(@isempty, tok);
gid  = zeros(size(L));
gid(isEV) = cellfun(@(c) str2double(c{1}), tok(isEV));
keep = ~(isEV & ~ismember(gid, keepGrids));
pageId  = cumsum(startsWith(L, '1'));                                % '1' in column 1 = new page
evPage  = unique(pageId(contains(L, 'R E A L   E I G E N V E C T O R   N O .')));
hasKept = accumarray(pageId + 1, isEV & keep, [max(pageId) + 1, 1]) > 0;
dropPage = ismember(pageId, evPage) & ~hasKept(pageId + 1);
writelines(L(keep & ~dropPage), f06Out);
nKept = numel(unique(gid(isEV & keep)));
end
