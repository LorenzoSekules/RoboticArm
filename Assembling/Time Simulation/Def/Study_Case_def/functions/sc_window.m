function W = sc_window(tileIdx, t_vec_slow, q_traj_slow, q_traj, T_pre, T_post)
% SC_WINDOW  Nominal time window in which tile 'tileIdx' is grabbed in the
% container, carried, and brought to its antenna slot.
%
% Mission waypoints (main.m + appendCollisionAvoidanceWaypoints) come in
% triplets pre/target/post, so for tile k:
%   grab   waypoint  wpG = 6k-4   (segment 6k-4 = lift,  P -> post)
%   post-grab        wpG+1        (segment 6k-3 = long transport)
%   pre-drop         wpD-1        (segment 6k-2 = approach to the slot)
%   drop   waypoint  wpD = 6k-1
% The window starts T_pre seconds before the lift begins (arm at rest on the
% grab pose, end of the 50 s grabbing pause) and ends T_post seconds after
% the arrival on the slot (inside the 50 s latching pause).

segLen = 240;
col = @(wp) (wp-1)*segLen + 1;
wpG = 6*tileIdx - 4;
wpD = 6*tileIdx - 1;

idxAt = @(wp) find(vecnorm(q_traj_slow - q_traj(:,col(wp)),Inf,1) < 1e-9);

iG = contiguousFirst(idxAt(wpG));   % grabbing pause
iD = contiguousFirst(idxAt(wpD));   % latching pause
iP = idxAt(wpG+1);  iP = iP(1);     % start of transport
iR = idxAt(wpD-1);  iR = iR(1);     % start of approach

tLift = t_vec_slow(iG(end));
t0    = tLift - T_pre;
tEnd  = t_vec_slow(iD(1)) + T_post;
sel   = t_vec_slow >= t0 - 1e-9 & t_vec_slow <= tEnd + 1e-9;

W.tileIdx = tileIdx;
W.t0      = t_vec_slow(find(sel,1));               % global time of window start
W.t       = t_vec_slow(sel) - W.t0;                % local time, starts at 0
W.q       = q_traj_slow(:,sel);                    % nominal joint reference
W.tLift      = tLift - W.t0;
W.tTransport = t_vec_slow(iP) - W.t0;
W.tApproach  = t_vec_slow(iR) - W.t0;
W.tArrival   = t_vec_slow(iD(1)) - W.t0;
W.tLatchEnd  = t_vec_slow(iD(end)) - W.t0;         % end of nominal latching pause
W.qGrab = q_traj(:,col(wpG));
W.qDrop = q_traj(:,col(wpD));

% tiles 1..k-1 already docked, k..7 still in the container
W.placements = [3*ones(1,tileIdx-1), ones(1,7-tileIdx+1)];
end


function g = contiguousFirst(idx)
% first contiguous run of indices
brk = find(diff(idx) > 1, 1);
if isempty(brk), g = idx; else, g = idx(1:brk); end
end
