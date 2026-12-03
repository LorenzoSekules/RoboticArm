function c = ring_colour(r)
%VLA.RING_COLOUR  Tile colour by ring: centre dark, then mid / light alternating.
if r == 0, c = vla.pal('g1');
elseif mod(r, 2) == 1, c = vla.pal('g2');
else, c = vla.pal('g3');
end
end
