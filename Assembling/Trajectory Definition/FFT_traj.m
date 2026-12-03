%% ESTRAZIONE DEL TRATTO CON MAX DELTA_Q PER CIASCUN GIUNTO
%N_seg = traj_options_slow.numSamples; % 241 * 5 = 1205 campioni slow_down
N_seg = traj_options_normal.numSamples; % slow_down_long
dt = t_vec_slow(2) - t_vec_slow(1);
Fs = 1 / dt;

% Istanti di inizio: Tratto 1 (t=0s), Tratto 5 (t=410s), Tratto 9 (t=820s), ...
t_starts = 0 : 650 : t_vec_slow(end);
num_traits = length(t_starts);

% Matrici di appoggio
delta_q_matrix = zeros(7, num_traits);
idx_matrix = zeros(7, num_traits);

for k = 1:num_traits
    [~, idx_0] = min(abs(t_vec_slow - t_starts(k)));
    idx_end = idx_0 + N_seg - 1;
    
    if idx_end > size(q_traj_slow, 2), break; end
    
    q_window = q_traj_slow(:, idx_0 : idx_end)';
    delta_q_matrix(:, k) = abs(q_window(end, :) - q_window(1, :))';
    idx_matrix(:, k) = idx_0;
end

% 1. Trova il tratto con il massimo salto Delta_q per ogni giunto
[max_dq_joints, best_trait_idx] = max(delta_q_matrix, [], 2);

% Asse frequenze FFT
f = Fs * (0 : floor(N_seg/2))' / N_seg;
w = 2 * pi * f;

%% PLOT DELLE SOLE 7 LINEE WORST-CASE
figure('Color', 'w', 'Name', 'FFT Worst-Case per Giunto');
hold on;

% Forza esplicitamente l'asse delle ascisse (frequenze) in scala logaritmica
set(gca, 'XScale', 'log');

colors_j = lines(7);
for j = 1:7
    % Estrai la finestra temporale in cui il giunto j ha il max Delta_q
    start_idx = idx_matrix(j, best_trait_idx(j));
    end_idx   = start_idx + N_seg - 1;
    q_signal  = q_traj_slow(j, start_idx : end_idx)';
    
    % Calcolo FFT del singolo giunto nel suo tratto peggiore
    Y = fft(q_signal);
    P2 = abs(Y / N_seg);
    P1 = P2(1 : floor(N_seg/2) + 1);
    P1(2:end-1) = 2 * P1(2:end-1);
    
    % Senza normalizzazione al picco
    P1_norm = P1;
    
    % Traccia la curva
    semilogx(w(2:end), 20*log10(P1_norm(2:end)), ...
        'Color', colors_j(j, :), 'LineWidth', 1.6, ...
        'DisplayName', sprintf('q_%d (Max |\\Delta q|=%.2f rad @ t=%.0fs)', ...
        j, max_dq_joints(j), t_starts(best_trait_idx(j))));
end

% Soglie
yline(-20, '--r', 'Soglia -20 dB', 'LineWidth', 1.4, 'LabelHorizontalAlignment', 'left');
yline(-40, ':k', 'Soglia -40 dB', 'LineWidth', 1.2, 'LabelHorizontalAlignment', 'left');

grid on; grid minor;
xlabel('\omega [rad/s]');
ylabel('Ampiezza [dB]');
title('Spettro sui Tratti con Massimo \Delta q (1 curva per giunto)');

% Limiti assi
xlim([1e-2, 10]);
% Se non normalizzi più, potresti dover disattivare o modificare ylim 
% se le curve escono dal range [-80, 5]. Nel caso, commenta la riga seguente:
% ylim([-80, 5]); 

legend('Location', 'southwest');
%% CALCOLO E RIEPILOGO DC_GAIN
tau_max = 0.82; % [Nm]
DC_gain_joints = tau_max ./ max_dq_joints;

fprintf('\n================== MAX DELTA_Q E DC_GAIN PEGGIORE PER GIUNTO ==================\n');
fprintf('Joint |  Max |Delta_q| [rad]  |  Tratto Inizio [s]  |  DC_Gain [Nm/rad]\n');
fprintf('-----------------------------------------------------------------------------\n');
for j = 1:7
    fprintf(' q_%d  |       %7.4f        |       %5.0f s       |     %7.4f\n', ...
        j, max_dq_joints(j), t_starts(best_trait_idx(j)), DC_gain_joints(j));
end
fprintf('=============================================================================\n\n');