%% DEF_LATCH_PARAMS  Mechanical parameters of the tile latches (RobotLPV_def).
% One latch per shared edge, at the edge midpoint and mid-thickness of the
% tiles (12 latches: 6 central-outer, 6 outer-outer). Each latch is a 6-DOF
% spring-damper, active when both tiles it connects are docked:
%   F = -K_latch_force  * dp - C_latch_force  * dv      (relative translation)
%   T = -K_latch_torque * th - C_latch_torque * w       (relative rotation)
% The central tile keeps its interface with the antenna support (brick) at
% the centre of its bottom face, with the K_tile_* / C_tile_* values.
%
% Default: each latch has the same constants as the old single mating joint
% (Data_sat_LPV_analytic). Change them here: everything else reads these.

K_latch_force  = K_tile_force;     % [N/m]
C_latch_force  = C_tile_force;     % [N s/m]
K_latch_torque = K_tile_torque;    % [N m/rad]
C_latch_torque = C_tile_torque;    % [N m s/rad]
