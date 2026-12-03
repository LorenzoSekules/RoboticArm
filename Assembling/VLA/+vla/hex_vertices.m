function V = hex_vertices(s, rot)
%VLA.HEX_VERTICES  Corners of a regular hexagon centred at the origin.
%
%   V = vla.hex_vertices(s, rot)
%
%   s   : flat-to-flat size [m]  (side a = s/sqrt(3), corner-to-corner 2a)
%   rot : false = pointy-top tile (corners at 30, 90, ... deg)
%         true  = flat-top tile   (corners at  0, 60, ... deg)
%   V   : [6 x 2] corners, counter-clockwise

a   = s/sqrt(3);
ang = ((30:60:330)' - 30*rot)*pi/180;
V   = a*[cos(ang), sin(ang)];
end
