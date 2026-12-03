% Assumendo t (vettore dei tempi) e q (matrice N x 7 delle traiettorie)
dt = t_vec_slow(2) - t_vec_slow(1);
Fs = 1/dt;                     % Frequenza di campionamento [Hz]
N =length(t_vec_slow);

% FFT per ciascuno dei 7 giunti
Y = fft(q_traj_slow');
P2 = abs(Y/N);
P1 = P2(1:floor(N/2)+1,:);
P1(2:end-1, :) = 2*P1(2:end-1, :);


% 1. Normalizzazione: dividiamo ogni colonna per il rispettivo valore massimo
P1_norm = P1./max(P1);

% Asse delle frequenze in rad/s
f = Fs*(0:(N/2))/N;            % [Hz]
w = 2*pi*f;                    % [rad/s]

% 2. Plot dello spettro normalizzato in dB
figure;
semilogx(w(2:end), 20*log10(P1_norm(2:end, :)), 'LineWidth', 3.5);
hold on;

% Linea di riferimento a -20 dB (10% dell'ampiezza massima)
yline(-20, '--r', 'Soglia -20 dB (10%)', 'LineWidth', 2.5, 'LabelHorizontalAlignment', 'left');
%yline(-40, ':k', 'Soglia -40 dB (1%)', 'LineWidth', 1.2, 'LabelHorizontalAlignment', 'left');

grid on;
grid minor;
xlabel('\omega [rad/s]');
ylabel('Amplitude [dB]');
title('Trajectory FFT Normalized');
xlim([1e-3, 10]);
ylim([-80, 5]);
legend([cellfun(@(x) sprintf('q_%d', x), num2cell(1:7), 'UniformOutput', false), {'-20 dB'}], ...
       'Location', 'southwest');

% 4. Plot corretto (escludiamo w=0 per la scala logaritmica)
figure;
subplot(2,1,1);
loglog(w(2:end), P1(2:end, :));
xlabel('\omega [rad/s]'); ylabel('|Q(j\omega)| [rad]');
grid on;
title('Spettro di ampiezza corretto (Log-Log)');
xlim([1e-4, 10]);

subplot(2,1,2);
semilogx(w(2:end), 20*log10(P1(2:end, :)));
xlabel('\omega [rad/s]'); ylabel('Ampiezza [dB]');
grid on;
title('Spettro in dB');
xlim([1e-4, 10]);