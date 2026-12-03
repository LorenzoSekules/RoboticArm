function dim_line(ax, p1, p2, off, label, col, hl, fs)
%VLA.DIM_LINE  Engineering dimension line between p1 and p2, shifted by off.
%
%   vla.dim_line(ax, p1, p2, off, label, col, hl, fs)
%   p1, p2 : [1 x 2] points; off: [1 x 2] shift of the dimension line;
%   col: colour; hl: arrow-head length (data units); fs: font size.

q1 = p1 + off;  q2 = p2 + off;
plot(ax, [p1(1) q1(1)], [p1(2) q1(2)], ':', 'Color', vla.pal('gr'));
plot(ax, [p2(1) q2(1)], [p2(2) q2(2)], ':', 'Color', vla.pal('gr'));
plot(ax, [q1(1) q2(1)], [q1(2) q2(2)], '-', 'Color', col, 'LineWidth', 1);
u = (q2 - q1)/norm(q2 - q1);  nn = [-u(2) u(1)];
for e = 1:2
    if e == 1, tip = q1; dir = u; else, tip = q2; dir = -u; end
    tri = [tip; tip + hl*dir + 0.35*hl*nn; tip + hl*dir - 0.35*hl*nn];
    patch(ax, tri(:,1), tri(:,2), col, 'EdgeColor', 'none');
end
ang = atan2d(u(2), u(1));
if ang > 90, ang = ang - 180; elseif ang < -90, ang = ang + 180; end
m = (q1 + q2)/2;
offn = off;  if norm(offn) > 0, offn = offn/norm(offn); else, offn = nn; end
text(ax, m(1) + 0.9*hl*offn(1), m(2) + 0.9*hl*offn(2), label, 'Rotation', ang, ...
     'HorizontalAlignment', 'center', 'VerticalAlignment', 'middle', ...
     'FontSize', fs, 'Color', col, 'FontWeight', 'bold', 'BackgroundColor', 'w', 'Margin', 1);
end
