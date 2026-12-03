function g = geometry_inputs(p)
%VLA.GEOMETRY_INPUTS  The parameters that define the reflector geometry.
%
%   g = vla.geometry_inputs(p)
%
%   Stored with data/antenna_geometry.mat by antenna_1_geometry.m; the
%   following steps compare them with antenna_params.m to detect a geometry
%   file that no longer matches the parameters (and then re-run step 1).
g = struct('optics', rmfield(p.optics, {'freq', 'rmsBudget', 'lambda'}), ...
           'tiling', p.tiling, 'launcher', p.launcher);
end
