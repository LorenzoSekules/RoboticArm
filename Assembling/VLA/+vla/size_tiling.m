function [s, yc] = size_tiling(k, F, D_eq, h_c, gap, rot)
%VLA.SIZE_TILING  Inverse sizing: tile size and tiling centre for k rings.
%
%   [s, yc] = vla.size_tiling(k, F, D_eq, h_c, gap, rot)
%
%   Two unknowns, two equations:
%     (1) lowest point of the aperture  y_min(s, yc) = h_c      (inner fzero on yc)
%     (2) equivalent diameter  sqrt(4 A_proj/pi)     = D_eq     (outer fzero on s)
%   Both are monotonic (y_min grows with yc, the area grows with s), so each
%   bracketed fzero has a unique root. First guess for s: flat untilted
%   tiles, N (sqrt(3)/2) s0^2 = pi D_eq^2 / 4.
%
%   s  : flat-to-flat tile size [m]
%   yc : y of the tangency point of the tiling plane (centre tile) [m]

nEdge = 12;
opts  = optimset('TolX', 1e-12, 'Display', 'off');
N     = 1 + 3*k*(k + 1);
s0    = sqrt(pi*D_eq^2/4/(N*sqrt(3)/2));

ycOf  = @(s) fzero(@(yc) lowest(s, yc) - h_c, [h_c, h_c + 2*(k + 1)*(s + gap) + 10], opts);
s     = fzero(@(s) deq(s, ycOf(s)) - D_eq, [0.6*s0, 1.6*s0], opts);
yc    = ycOf(s);

    function y = lowest(s, yc)
        [~, y] = vla.aperture_eval(s, yc, k, F, gap, nEdge, rot);
    end

    function D = deq(s, yc)
        A = vla.aperture_eval(s, yc, k, F, gap, nEdge, rot);
        D = sqrt(4*A/pi);
    end
end
