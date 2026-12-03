%COMPARE_MSD Simula msd.slx e confronta lo spostamento con ode45 e con la soluzione analitica.

here = fileparts(mfilename('fullpath'));
msd_params;

% --- Simulink ---
open_system(fullfile(here, 'msd.slx'));
out  = sim('msd', 'ReturnWorkspaceOutputs', 'on');
t_sl = out.tout;
x_sl = out.yout{1}.Values.Data;

% --- ode45 sullo stesso sistema: z = [x; v] ---
F   = @(t) msd_F_step * (t >= 0);
rhs = @(t, z) [z(2); (F(t) - msd_c*z(2) - msd_k*z(1)) / msd_m];
opts = odeset('RelTol', 1e-8, 'AbsTol', 1e-10);
sol  = ode45(rhs, [0 msd_t_end], [msd_x0; msd_v0], opts);
x_ode = deval(sol, t_sl, 1).';

% --- soluzione analitica (sottosmorzato, condizioni iniziali nulle) ---
wn   = sqrt(msd_k/msd_m);
zeta = msd_c / (2*sqrt(msd_k*msd_m));
wd   = wn*sqrt(1 - zeta^2);
x_ss = msd_F_step / msd_k;
x_an = x_ss * (1 - exp(-zeta*wn*t_sl) .* (cos(wd*t_sl) + zeta/sqrt(1-zeta^2)*sin(wd*t_sl)));

fprintf('wn = %.4f rad/s, zeta = %.4f, x_ss = %.4f m\n', wn, zeta, x_ss);
fprintf('max|x_Simulink - x_ode45|    = %.3e m\n', max(abs(x_sl - x_ode)));
fprintf('max|x_Simulink - x_analitica| = %.3e m\n', max(abs(x_sl - x_an)));
fprintf('max|x_ode45    - x_analitica| = %.3e m\n', max(abs(x_ode - x_an)));
[pk, ipk] = max(x_sl);
fprintf('Picco Simulink: x = %.5f m a t = %.4f s (teoria t_p = %.4f s)\n', pk, t_sl(ipk), pi/wd);
fprintf('x(%g s): Simulink = %.6f, ode45 = %.6f\n', msd_t_end, x_sl(end), x_ode(end));

% --- grafico ---
fig = figure('Name', 'msd: Simulink vs ode45', 'Color', 'w');
tiledlayout(fig, 2, 1, 'TileSpacing', 'compact');
nexttile;
plot(t_sl, x_sl, 'LineWidth', 2.5, 'DisplayName', 'Simulink (msd.slx)'); hold on;
plot(t_sl, x_ode, '--', 'LineWidth', 1.5, 'DisplayName', 'ode45');
yline(x_ss, ':', 'x_{ss} = F/k', 'HandleVisibility', 'off');
grid on; ylabel('x [m]'); legend('Location', 'southeast');
title(sprintf('Massa-molla-smorzatore: m = %g kg, k = %g N/m, c = %g N s/m, F = %g N', ...
      msd_m, msd_k, msd_c, msd_F_step));
nexttile;
plot(t_sl, x_sl - x_ode, 'LineWidth', 1);
grid on; xlabel('t [s]'); ylabel('x_{SL} - x_{ode45} [m]'); title('Differenza');
exportgraphics(fig, fullfile(here, 'msd_vs_ode45.png'), 'Resolution', 150);
