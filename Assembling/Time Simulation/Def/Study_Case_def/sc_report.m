%% SC_REPORT  Figures of the study-case campaigns with the +-15 deg LPV controller
% (point-3 model RobotLPV_StudyCase_def: latches on the tile edges, rho
% = t_nom/T_GLOBAL computed inside the model and logged in log_rho).
% Needs the workspace of sc_setup_workspace (t_vec_slow, q_traj_slow, robot,
% T_GLOBAL_TRAJ) and results_A.mat / results_B.mat from run_study_cases.
% Writes in the Study_Case_def folder (PNG + FIG):
%   fig_A_trajectories  joint angles: nominal vs reconfigured reference vs measured
%   fig_A_geometry      where the arm passes, nominal vs A = 15 deg, and the KOZ
%   fig_A_timehist      KOZ clearance, RW torque, attitude, joint deviation
%   fig_B_deviation     joint deviation from the configuration assumed by the
%                       scheduler, with the +-15 deg design band
%   fig_B_timehist      failed latch / back-off / retry: distance, RW torque,
%                       attitude, scheduling variable
%   fig_B_geometry      top view of the radial back-off

scDir  = fileparts(mfilename('fullpath'));
RW_MAX = 0.82; BOUND = 15;
ctx    = struct('tv',t_vec_slow - t_vec_slow(1),'qv',q_traj_slow,'Tg',T_GLOBAL_TRAJ);
cBlue = [0 0.447 0.741]; cRed = [0.85 0.325 0.098]; cGreen = [0.466 0.674 0.188];
cGray = [0.55 0.55 0.55]; cKoz = [0.85 0.1 0.1];
Ashow = [0 5 10 15 20 30];

SA = load(fullfile(scDir,'results_A.mat'),'RES','W','koz'); RA = SA.RES; W = SA.W; koz = SA.koz;
SB = load(fullfile(scDir,'results_B.mat'),'RES');            RB = SB.RES;
pick = @(RES,A) RES(find([RES.A] == A & strcmp({RES.rho},'progress'),1));

a15 = pick(RA,15);
win = a15.info.window;
phA.int = [W.tLift W.tTransport; win; win(2) W.tApproach; W.tApproach W.tArrival; W.tArrival W.t(end)];
phA.lab = {'lift','reconfiguration','transport','approach','docking'};
phA.col = [0.6 0.6 0.6; cBlue; 0.93 0.69 0.13; 0.30 0.75 0.93; cGreen];

b15 = pick(RB,15);
opt = b15.info.opt;
tB  = W.tArrival + cumsum([0 opt.Tfail opt.Tout opt.Twait opt.Tback]);
phB.int = [tB(1:4).' tB(2:5).'];
phB.lab = {'latch fails','back-off','wait','re-approach'};
phB.col = [0.85 0.33 0.10; 0.93 0.69 0.13; 0.6 0.6 0.6; 0.30 0.75 0.93];

%% ---------------- Scenario A: joint trajectories -------------------------
[tq,q] = getQ(a15.R);
fig = newFig('Scenario A - joint trajectories');
tl = tiledlayout(fig,4,2,'TileSpacing','compact','Padding','compact');
for j = 1:7
    ax = nexttile(tl); hold(ax,'on'); grid(ax,'on');
    xregion(ax,win(1),win(2),'FaceColor',cBlue,'FaceAlpha',0.07,'HandleVisibility','off');
    plot(ax, W.t, rad2deg(W.q(j,:)), 'k--', 'LineWidth',1.2, 'DisplayName','nominal reference');
    plot(ax, a15.R.run.t, rad2deg(a15.R.run.qref(j,:)), 'Color',cBlue, 'LineWidth',1.4, 'DisplayName','reconfigured reference (A = 15°)');
    plot(ax, tq, rad2deg(q(:,j)), ':', 'Color',cRed, 'LineWidth',1.4, 'DisplayName','measured (LPV ±15°)');
    ylabel(ax, sprintf('q_%d [deg]',j)); xlim(ax,[0 W.t(end)]);
    if j == 1, legend(ax,'Location','best','FontSize',8); end
end
ax = nexttile(tl); hold(ax,'on'); grid(ax,'on');
xregion(ax,win(1),win(2),'FaceColor',cBlue,'FaceAlpha',0.07,'HandleVisibility','off');
Alist = unique([RA.A]); Alist = Alist(Alist > 0);
cm = parula(numel(Alist)+2);
for i = 1:numel(Alist)
    r = pick(RA,Alist(i));
    dev = rad2deg(max(abs(r.R.run.qref - W.q),[],1));
    lw = 1; if Alist(i) == 15, lw = 2.2; end
    plot(ax, W.t, dev, 'Color',cm(i,:), 'LineWidth',lw, 'DisplayName',sprintf('A = %g°',Alist(i)));
end
qs = schedConf(a15.R, tq, ctx);
plot(ax, tq, rad2deg(max(abs(q - qs),[],2)), 'r:', 'LineWidth',1.4, 'DisplayName','measured |q - q_{nom}(\rho)|, A = 15°');
yline(ax, BOUND, 'k--', '±15° design bound', 'HandleVisibility','off');
ylabel(ax,'max_j |\Deltaq_j| [deg]'); xlim(ax,[0 W.t(end)]);
legend(ax,'Location','northeast','FontSize',7,'NumColumns',2);
xlabel(tl,'local time [s]   (shaded: null-space reconfiguration window)');
title(tl, sprintf(['Scenario A - null-space reconfiguration during the transport of tile %d ' ...
    '(tiles 1-%d docked): end-effector path unchanged, peak joint deviation A'], W.tileIdx, W.tileIdx-1));
%saveFig(fig, scDir, 'fig_A_trajectories');

%% ---------------- Scenario A: geometry (nominal vs 15 deg, KOZ) ----------
i1  = 1:max(1,round(1/median(diff(W.t)))):numel(W.t);          % ~1 s grid
cN  = sc_arm_clearance(W.q(:,i1), robot, koz);
cD  = sc_arm_clearance(a15.R.run.qref(:,i1), robot, koz);
[~,ic] = min(cN); tc = W.t(i1(ic));                            % deepest nominal intrusion
inK = W.t(i1(cN < 0)); tIn = [min(inK) max(inK)];
cMeas = sc_arm_clearance(q.', robot, koz);
ghost = i1(cN < 0); ghost = ghost(1:max(1,round(numel(ghost)/6)):end);
[~,Pn] = sc_fk(W.q(:,i1(ic)), robot);
[~,Pd] = sc_fk(a15.R.run.qref(:,i1(ic)), robot);

fig = newFig('Scenario A - geometry');
tl = tiledlayout(fig,1,2,'TileSpacing','compact','Padding','compact');
for p = 1:2
    ax = nexttile(tl); hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
    drawSphere(ax, koz, cKoz);
    for g = ghost
        [~,P] = sc_fk(W.q(:,g), robot);
        plot3(ax, P(1,:),P(2,:),P(3,:), '-', 'Color',[0.2 0.2 0.2 0.25], 'LineWidth',1, 'HandleVisibility','off');
        [~,P] = sc_fk(a15.R.run.qref(:,g), robot);
        plot3(ax, P(1,:),P(2,:),P(3,:), '-', 'Color',[cBlue 0.25], 'LineWidth',1, 'HandleVisibility','off');
    end
    iw = i1(W.t(i1) >= win(1) & W.t(i1) <= win(2));
    EN = zeros(3,numel(iw)); ED = EN; EE = EN;
    for k2 = 1:numel(iw)
        [~,P] = sc_fk(W.q(:,iw(k2)), robot);              EN(:,k2) = P(:,4); EE(:,k2) = P(:,8);
        [~,P] = sc_fk(a15.R.run.qref(:,iw(k2)), robot);   ED(:,k2) = P(:,4);
    end
    plot3(ax, EN(1,:),EN(2,:),EN(3,:), 'k--', 'LineWidth',1.3, 'DisplayName','elbow path, nominal');
    plot3(ax, ED(1,:),ED(2,:),ED(3,:), '--', 'Color',cBlue, 'LineWidth',1.3, 'DisplayName','elbow path, A = 15°');
    plot3(ax, EE(1,:),EE(2,:),EE(3,:), '-', 'Color',[0.4 0.4 0.4], 'LineWidth',3, 'DisplayName','end-effector path (same in both)');
    plot3(ax, Pn(1,:),Pn(2,:),Pn(3,:), '-o', 'Color','k', 'LineWidth',2.5, 'MarkerSize',4, ...
        'MarkerFaceColor','k', 'DisplayName',sprintf('nominal arm at t = %.0f s', tc));
    plot3(ax, Pd(1,:),Pd(2,:),Pd(3,:), '-o', 'Color',cBlue, 'LineWidth',2.5, 'MarkerSize',4, ...
        'MarkerFaceColor',cBlue, 'DisplayName',sprintf('reconfigured arm (A = 15°) at t = %.0f s', tc));
    plot3(ax, Pn(1,2),Pn(2,2),Pn(3,2), 'kd', 'MarkerSize',8, 'MarkerFaceColor','w', 'HandleVisibility','off');
    plot3(ax, Pn(1,6),Pn(2,6),Pn(3,6), 'kd', 'MarkerSize',8, 'MarkerFaceColor','w', 'HandleVisibility','off');
    xlabel(ax,'x [m]'); ylabel(ax,'y [m]'); zlabel(ax,'z [m]');
    if p == 1
        drawTiles(ax, W, robot, cGray);
        plot3(ax,0,0,0,'ks','MarkerSize',10,'MarkerFaceColor','k','DisplayName','arm base');
        text(ax, Pn(1,2),Pn(2,2),Pn(3,2)-0.35, 'shoulder', 'FontSize',8, 'HorizontalAlignment','center');
        text(ax, Pn(1,6),Pn(2,6),Pn(3,6)+0.3, 'wrist', 'FontSize',8, 'HorizontalAlignment','center');
        text(ax, koz.center(1)+0.5,koz.center(2),koz.center(3)-0.5, 'KOZ', 'FontSize',9, ...
            'Color',cKoz, 'FontWeight','bold');
        view(ax,-35,22);
        title(ax,'overview');
        legend(ax,'Location','southoutside','NumColumns',2,'FontSize',8);
    else
        % camera perpendicular to the shoulder-wrist axis and to the elbow
        % shift: both arm triangles are seen side by side, shift pointing up
        ax_sw = Pn(:,6) - Pn(:,2); ax_sw = ax_sw/norm(ax_sw);
        u = Pd(:,4) - Pn(:,4); u = u - (u.'*ax_sw)*ax_sw; u = u/norm(u);
        dv = cross(ax_sw, u);
        view(ax, dv.'); camup(ax, u.');
        L = 0.55; c0 = koz.center;
        xlim(ax, c0(1)+[-L L]); ylim(ax, c0(2)+[-L L]); zlim(ax, c0(3)+[-L L]);
        axis(ax,'off');
        e = (Pn(:,2) - Pn(:,4))/norm(Pn(:,2) - Pn(:,4));     % along the upper arm
        lp = Pn(:,4) + 0.62*e - 0.07*u;
        text(ax, lp(1),lp(2),lp(3), 'nominal arm', 'FontSize',9, 'FontWeight','bold', 'HorizontalAlignment','center');
        e = (Pd(:,2) - Pd(:,4))/norm(Pd(:,2) - Pd(:,4));
        lp = Pd(:,4) + 0.40*e + 0.07*u;
        text(ax, lp(1),lp(2),lp(3), 'reconfigured arm, A = 15°', 'FontSize',9, 'FontWeight','bold', ...
            'Color',cBlue, 'HorizontalAlignment','center');
        lp = c0 - (koz.radius + 0.07)*u;
        text(ax, lp(1),lp(2),lp(3), sprintf('KOZ (r = %.2f m)', koz.radius), 'FontSize',9, ...
            'FontWeight','bold', 'Color',cKoz, 'HorizontalAlignment','center');
        text(ax, 0.5, 0.06, {sprintf('zoom at t = %.0f s, view perpendicular to the shoulder-wrist axis', tc), ...
            'faint lines: arm while the nominal one is inside the KOZ'}, 'Units','normalized', ...
            'HorizontalAlignment','center', 'FontWeight','bold', 'FontSize',10);
    end
    camlight(ax,'headlight'); lighting(ax,'gouraud');
end
title(tl, {sprintf(['Scenario A - spherical keep-out zone (r = %.2f m): the nominal arm is inside it ' ...
    'for t = %.0f-%.0f s (up to %.1f cm)'], koz.radius, tIn, -100*min(cN)), ...
    sprintf(['with the 15° self-motion the arm passes beside it: clearance %.1f cm planned, ' ...
    '%.1f cm measured; end-effector path unchanged'], 100*min(cD), 100*min(cMeas))});
%saveFig(fig, scDir, 'fig_A_geometry');

%% ---------------- Scenario A: time histories -----------------------------
fig = newFig('Scenario A - time histories');
tl = tiledlayout(fig,4,1,'TileSpacing','compact','Padding','compact');
ax = gobjects(1,4);
for i = 1:4, ax(i) = nexttile(tl); hold(ax(i),'on'); grid(ax(i),'on'); phaseRegions(ax(i), phA); end
cm = turbo(numel(Ashow)+1);
for i = 1:numel(Ashow)
    r = pick(RA,Ashow(i)); if isempty(r) || ~r.M.ok, continue; end
    lw = 1; if Ashow(i) == 15, lw = 2.2; end
    [tr,qr] = getQ(r.R);
    plot(ax(1), tr, 100*sc_arm_clearance(qr.', robot, koz), 'Color',cm(i,:), 'LineWidth',lw, ...
        'DisplayName',sprintf('A = %g°',Ashow(i)));
    plot(ax(2), r.R.log_tau_aocs.Time, max(abs(asRows(r.R.log_tau_aocs.Data,3)),[],2), 'Color',cm(i,:), 'LineWidth',lw);
    [ta,att] = getAtt(r.R);
    plot(ax(3), ta, att, 'Color',cm(i,:), 'LineWidth',lw);
    plot(ax(4), tr, rad2deg(max(abs(qr - schedConf(r.R,tr,ctx)),[],2)), 'Color',cm(i,:), 'LineWidth',lw);
end
yregion(ax(1), -100*koz.radius, 0, 'FaceColor',cKoz, 'FaceAlpha',0.10, 'HandleVisibility','off');
yline(ax(1), 0, '-', 'KOZ boundary', 'Color',cKoz, 'HandleVisibility','off');
ylabel(ax(1),'arm clearance from KOZ [cm]'); ylim(ax(1),[-15 60]);
phaseLabels(ax(1), phA, 54);
legend(ax(1),'Location','east','FontSize',7);
yline(ax(2), RW_MAX, 'r--', '0.82 Nm limit', 'HandleVisibility','off');
ylabel(ax(2),'max |RW torque| [Nm]'); ylim(ax(2),[0 0.9]);
ylabel(ax(3),'base attitude error [deg]');
yregion(ax(4), 0, BOUND, 'FaceColor',cGreen, 'FaceAlpha',0.08, 'HandleVisibility','off');
yline(ax(4), BOUND, 'k--', '±15° design set', 'HandleVisibility','off');
ylabel(ax(4),'max_j |q_j - q_{nom,j}(\rho)| [deg]'); ylim(ax(4),[0 32]);
xlabel(ax(4),'local time [s]');
linkaxes(ax,'x'); xlim(ax(1), [0 W.t(end)]);
title(tl, sprintf(['Scenario A - null-space reconfiguration around the keep-out zone during the transport ' ...
    'of tile %d (LPV ±15°, measured arm)'], W.tileIdx));
%saveFig(fig, scDir, 'fig_A_timehist');

%% ---------------- Scenario B: joint deviation ----------------------------
[tq,q] = getQ(b15.R);
qs  = schedConf(b15.R, tq, ctx);
qsr = schedConf(b15.R, b15.R.run.t(:), ctx);
fig = newFig('Scenario B - joint deviation');
tl = tiledlayout(fig,4,2,'TileSpacing','compact','Padding','compact');
xl = [W.tApproach + 60, b15.R.run.Tsim];
for j = 1:7
    ax = nexttile(tl); hold(ax,'on'); grid(ax,'on');
    yregion(ax,-BOUND,BOUND,'FaceColor',cGreen,'FaceAlpha',0.08,'HandleVisibility','off');
    phaseRegions(ax, phB);
    plot(ax, b15.R.run.t, rad2deg(b15.R.run.qref(j,:) - qsr(:,j).'), '--', 'Color',cBlue, 'LineWidth',1.3, 'DisplayName','reference');
    plot(ax, tq, rad2deg(q(:,j) - qs(:,j)), 'Color',cRed, 'LineWidth',1.4, 'DisplayName','measured');
    yline(ax,[-BOUND BOUND],'k--','HandleVisibility','off');
    xline(ax, b15.M.t_dock, 'k-', 'HandleVisibility','off');
    ylim(ax,[-20 20]); xlim(ax,xl);
    ylabel(ax, sprintf('\\Deltaq_%d [deg]',j));
    if j <= 2, phaseLabels(ax, phB, 18, b15.M.t_dock); end
    if j == 1, legend(ax,'Location','southwest','FontSize',8); end
end
ax = nexttile(tl); hold(ax,'on'); grid(ax,'on');
yregion(ax,0,BOUND,'FaceColor',cGreen,'FaceAlpha',0.08,'HandleVisibility','off');
phaseRegions(ax, phB);
xline(ax, b15.M.t_dock, 'k-', 'HandleVisibility','off');
plot(ax, tq, rad2deg(max(abs(q - qs),[],2)), 'Color',cRed, 'LineWidth',1.6, 'DisplayName','measured, all joints');
yline(ax, BOUND, 'k--', '±15°', 'HandleVisibility','off');
ylabel(ax,'max_j |\Deltaq_j| [deg]'); xlim(ax,xl); ylim(ax,[0 20]);
legend(ax,'Location','northwest','FontSize',8);
xlabel(tl, 'local time [s]   (vertical line: tile docked at the second attempt)');
title(tl, {sprintf(['Scenario B - failed latching of tile %d, radial back-off of %.2f m and retry ' ...
    '(A = 15°, LPV ±15°, \\rho = t_{nom}/T_{GLOBAL})'], W.tileIdx, b15.info.backoff_m), ...
    '\Deltaq = deviation of each joint from the configuration the scheduler assumes, q_{nom}(\rho); green band = ±15° design set'});
%saveFig(fig, scDir, 'fig_B_deviation');

%% ---------------- Scenario B: time histories -----------------------------
fig = newFig('Scenario B - time histories');
tl = tiledlayout(fig,4,1,'TileSpacing','compact','Padding','compact');
ax = gobjects(1,4);
for i = 1:4, ax(i) = nexttile(tl); hold(ax(i),'on'); grid(ax(i),'on'); phaseRegions(ax(i), phB); end
cm = turbo(numel(Ashow)+1);
for i = 1:numel(Ashow)
    r = pick(RB,Ashow(i)); if isempty(r) || ~r.M.ok, continue; end
    lw = 1; if Ashow(i) == 15, lw = 2.2; end
    nm = sprintf('A = %g° (%.2f m)', Ashow(i), r.info.backoff_m);
    plot(ax(1), r.R.log_dist.Time, squeeze(r.R.log_dist.Data), 'Color',cm(i,:), 'LineWidth',lw, 'DisplayName',nm);
    plot(ax(2), r.R.log_tau_aocs.Time, max(abs(asRows(r.R.log_tau_aocs.Data,3)),[],2), 'Color',cm(i,:), 'LineWidth',lw);
    [ta,att] = getAtt(r.R);
    plot(ax(3), ta, att, 'Color',cm(i,:), 'LineWidth',lw);
end
yline(ax(1), 0.015, 'k:', 'latch tolerance 15 mm', 'HandleVisibility','off');
ylabel(ax(1),'tile distance to slot [m]'); ylim(ax(1),[0 1.25]);
phaseLabels(ax(1), phB, 1.15);
legend(ax(1),'Location','east','FontSize',7);
yline(ax(2), RW_MAX, 'r--', '0.82 Nm limit', 'HandleVisibility','off');
text(ax(2), tB(5)+3, 0.65, {'re-docking impact','(tile still moving)'}, 'FontSize',8);
text(ax(2), tB(2)+2, 0.65, 'back-off', 'FontSize',8);
ylabel(ax(2),'max |RW torque| [Nm]'); ylim(ax(2),[0 0.9]);
ylabel(ax(3),'base attitude error [deg]');
[tr,rr] = getRho(b15.R);
plot(ax(4), tr, 100*rr, 'Color',cRed, 'LineWidth',1.6, ...
    'DisplayName','\rho = t_{nom}/T_{GLOBAL} (mission time of the guidance: stops with q_{nom})');
ylabel(ax(4),'\rho [% of mission]'); legend(ax(4),'Location','northwest','FontSize',8);
xlabel(ax(4),'local time [s]');
linkaxes(ax,'x'); xlim(ax(1), xl);
title(tl, sprintf('Scenario B - failed latching, radial back-off and retry of tile %d (LPV ±15°, \\rho = t_{nom}/T_{GLOBAL})', W.tileIdx));
%saveFig(fig, scDir, 'fig_B_timehist');

%% ---------------- Scenario B: geometry (top view) ------------------------
fig = newFig('Scenario B - geometry');
ax = axes(fig); hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
drawTiles(ax, W, robot, cGray);
TD = sc_fk(W.qDrop, robot);
c0 = opt.antennaCenter; rdir = b15.info.radialDir;
rEnd = TD(1:3,4) + 1.4*rdir;
plot3(ax, [c0(1) rEnd(1)], [c0(2) rEnd(2)], TD(3,4)*[1 1], 'k-.', 'LineWidth',1, 'DisplayName','radial line from the antenna centre');
plot3(ax, c0(1), c0(2), TD(3,4), 'k+', 'MarkerSize',10, 'LineWidth',1.5, 'HandleVisibility','off');
[~,PD] = sc_fk(W.qDrop, robot);
plot3(ax, PD(1,:),PD(2,:),PD(3,:), '-o', 'Color',cGray, 'LineWidth',2.5, 'MarkerSize',4, 'MarkerFaceColor',cGray, 'DisplayName','arm on the slot');
qOut = W.qDrop + deg2rad(b15.info.dq_deg);
[~,PO] = sc_fk(qOut, robot);
plot3(ax, PO(1,:),PO(2,:),PO(3,:), '-o', 'Color',cBlue, 'LineWidth',2.5, 'MarkerSize',4, 'MarkerFaceColor',cBlue, 'DisplayName','arm backed off, A = 15°');
iR = find(tq >= W.tArrival);
E = zeros(3,numel(iR));
for i = 1:numel(iR), Ti = sc_fk(q(iR(i),:).', robot); E(:,i) = Ti(1:3,4); end
plot3(ax, E(1,:),E(2,:),E(3,:), 'Color',cRed, 'LineWidth',2, 'DisplayName','measured end-effector path, A = 15°');
for i = 1:numel(Ashow)
    r = pick(RB,Ashow(i)); if isempty(r) || Ashow(i) == 0, continue; end
    p = TD(1:3,4) + r.info.backoff_m*r.info.radialDir;
    plot3(ax, p(1),p(2),p(3), 'kx', 'MarkerSize',8, 'LineWidth',1.5, 'HandleVisibility','off');
    text(ax, p(1)-0.12,p(2)+0.04,p(3), sprintf('%g° (%.2f m)',Ashow(i),r.info.backoff_m), ...
        'FontSize',8, 'HorizontalAlignment','right');
end
plot3(ax,0,0,0,'ks','MarkerSize',10,'MarkerFaceColor','k','DisplayName','arm base');
view(ax,2); xlabel(ax,'x [m]'); ylabel(ax,'y [m]');
legend(ax,'Location','eastoutside');
title(ax, {'Scenario B - radial back-off after the failed latch (top view)', ...
    'x: back-off end point for each peak joint excursion A'});
%saveFig(fig, scDir, 'fig_B_geometry');

%% ---------------- console summary ----------------------------------------
fprintf('\n%-3s %5s | %8s %8s %9s %9s %9s %8s\n','sc','A','att_deg','RW_Nm','track_deg','dq_deg','KOZ_cm','dock_s');
for s = ["A","B"]
    if s == "A", RES = RA; else, RES = RB; end
    [~,o] = sort([RES.A]);
    for r = RES(o)
        if s == "A", w = win; else, w = [W.tArrival r.R.run.Tsim]; end
        P = phaseMetrics(r.R, w, ctx);
        kc = NaN;
        if s == "A", [~,qr] = getQ(r.R); kc = 100*min(sc_arm_clearance(qr.', robot, koz)); end
        fprintf('%-3s %5g | %8.3f %8.3f %9.2f %9.2f %9.1f %8.1f\n', s, r.A, P.att, P.rw, P.track, P.mismatch, kc, r.M.t_dock);
    end
end
fprintf('(att, RW, track: peak in the reconfiguration window (A) / from the failed arrival to the end (B);\n');
fprintf(' dq: max_t,j |q - q_nom(rho)| over the run; KOZ: min measured arm clearance, < 0 = inside)\n');


%% ======================== local functions ===============================
function fig = newFig(name)
fig = figure('Color','w','Position',[60 60 1300 820],'Name',name,'Visible','on');
end

function saveFig(fig, scDir, name)
exportgraphics(fig, fullfile(scDir,[name '.png']), 'Resolution',150);
fig.CreateFcn = 'set(gcbo,''Visible'',''on'')';     % visible when re-opened
savefig(fig, fullfile(scDir,[name '.fig']));
close(fig);
end

function X = asRows(D, n)
X = squeeze(D); if size(X,2) ~= n, X = X.'; end
end

function [t,q] = getQ(R)
t = R.log_q.Time; q = asRows(R.log_q.Data,7);
end

function [t,a] = getAtt(R)
t = R.log_att.Time; a = rad2deg(vecnorm(asRows(R.log_att.Data,3),2,2));
end

function [t,r] = getRho(R)
% rho logged by the model (duplicate time stamps at events removed)
t = R.log_rho.Time(:); r = squeeze(R.log_rho.Data); r = r(:);
[t,iu] = unique(t,'last'); r = r(iu);
end

function qs = schedConf(R, t, ctx)
% configuration the LPV scheduler assumes: nominal trajectory at rho*T_GLOBAL
[tr,rr] = getRho(R);
rho = interp1(tr, rr, t, 'linear', 'extrap');
qs  = interp1(ctx.tv, ctx.qv.', rho*ctx.Tg, 'linear', 'extrap');
end

function P = phaseMetrics(R, win, ctx)
[t,q] = getQ(R);
qr  = interp1(R.run.t, R.run.qref.', t);
in  = t >= win(1) & t <= win(2);
P.track = rad2deg(max(max(abs(qr(in,:) - q(in,:)))));
P.mismatch = rad2deg(max(max(abs(q - schedConf(R,t,ctx)))));
[ta,att] = getAtt(R);
P.att = max(att(ta >= win(1) & ta <= win(2)));
tw = R.log_tau_aocs.Time; tau = max(abs(asRows(R.log_tau_aocs.Data,3)),[],2);
P.rw = max(tau(tw >= win(1) & tw <= win(2)));
end

function phaseRegions(ax, ph)
for i = 1:size(ph.int,1)
    xregion(ax, ph.int(i,1), ph.int(i,2), 'FaceColor',ph.col(i,:), 'FaceAlpha',0.10, 'HandleVisibility','on');
end
end

function phaseLabels(ax, ph, y, tDock)
for i = 1:size(ph.int,1)
    text(ax, mean(ph.int(i,:)), y, ph.lab{i}, 'HorizontalAlignment','center', 'FontSize',7, 'FontWeight','bold');
end
if nargin > 3 && ~isempty(tDock)
    text(ax, tDock+2, y, 'docked', 'HorizontalAlignment','left', 'FontSize',7, 'FontWeight','bold');
end
end

function drawSphere(ax, koz, col)
[xs,ys,zs] = sphere(48);
surf(ax, koz.center(1) + koz.radius*xs, koz.center(2) + koz.radius*ys, koz.center(3) + koz.radius*zs, ...
    'FaceColor',col, 'FaceAlpha',0.40, 'EdgeColor','none', ...
    'DisplayName',sprintf('keep-out zone (r = %.2f m)', koz.radius));
end

function drawTiles(ax, W, robot, col)
% Schematic hexagonal tiles (side 1 m) at the end-effector drop height:
% tiles 1..k-1 docked (filled), slot of tile k (dashed).
ctr = [3.8 0; 3.8+sqrt(3) 0; 3.8+sqrt(3)/2 -1.5; 3.8-sqrt(3)/2 -1.5; ...
       3.8-sqrt(3) 0; 3.8-sqrt(3)/2 1.5; 3.8+sqrt(3)/2 1.5];
TD = sc_fk(W.qDrop, robot); z = TD(3,4);
ang = deg2rad(30:60:390);
for k = 1:W.tileIdx
    x = ctr(k,1) + cos(ang); y = ctr(k,2) + sin(ang);
    if k < W.tileIdx
        patch(ax, x, y, z*ones(size(x)), col, 'FaceAlpha',0.35, 'EdgeColor',col*0.6, ...
            'HandleVisibility', hv(k == 1), 'DisplayName','docked tiles (schematic)');
    else
        plot3(ax, x, y, z*ones(size(x)), '--', 'Color',col*0.6, 'LineWidth',1.2, 'DisplayName',sprintf('slot of tile %d',k));
    end
    text(ax, ctr(k,1), ctr(k,2), z, sprintf('T%d',k), 'HorizontalAlignment','center', 'FontSize',8);
end
end

function s = hv(tf)
if tf, s = 'on'; else, s = 'off'; end
end
