function c = pal(name)
%VLA.PAL  Project colour palette (same colours in every figure).
%   g1/g2/g3 dark/mid/light green (tiles), or = orange (feed, limits, errors),
%   gr = grey (construction lines), tx = text, rf = blue (RF volumes),
%   bad = red (blocking / failures).
switch name
    case 'g1',  c = [44 95 45]/255;
    case 'g2',  c = [154 188 101]/255;
    case 'g3',  c = [201 216 182]/255;
    case 'or',  c = [180 83 9]/255;
    case 'gr',  c = [107 114 128]/255;
    case 'tx',  c = [26 26 26]/255;
    case 'rf',  c = [37 99 160]/255;
    case 'bad', c = [185 28 28]/255;
    otherwise,  error('Unknown colour "%s".', name);
end
end
