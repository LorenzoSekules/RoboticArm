function cmap = colormaps(kind, n)
%VLA.COLORMAPS  Colour maps of the project.
%   'sequential' : light -> dark orange (one hue, error magnitudes)
%   'diverging'  : blue - light grey - orange (signed quantities, neutral midpoint)
if nargin < 2, n = 256; end
switch kind
    case 'sequential', c = [253 240 228; 230 140 60; 120 50 5]/255;
    case 'diverging',  c = [37 99 160; 236 238 240; 180 83 9]/255;
    otherwise, error('Unknown colour map "%s".', kind);
end
cmap = interp1([0 0.5 1], c, linspace(0, 1, n));
end
