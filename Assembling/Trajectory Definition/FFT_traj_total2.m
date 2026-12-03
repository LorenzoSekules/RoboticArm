
%% ============================================================
%  FFT DELLE TRAIETTORIE + f99 + FREQUENZA A -20 dB
%
%  Assumendo:
%       t_vec_slow : vettore Nx1 dei tempi [s]
%       q_traj_slow: matrice Nx7 delle traiettorie [rad]
%
%  Output:
%       f99, w99       -> frequenza contenente il 99% dell'energia
%       f20, w20       -> frequenza alla soglia -20 dB
% =============================================================



%% ------------------------------------------------------------
% 1. Parametri di campionamento
% ------------------------------------------------------------

dt = t_vec_slow(2) - t_vec_slow(1);
Fs = 1/dt;                      % Frequenza di campionamento [Hz]

N = length(t_vec_slow);

fprintf('--------------------------------------------\n');
fprintf('Parametri di campionamento\n');
fprintf('--------------------------------------------\n');
fprintf('N              = %d samples\n', N);
fprintf('dt             = %.6f s\n', dt);
fprintf('Fs             = %.3f Hz\n', Fs);
fprintf('Frequenza Nyquist = %.3f Hz\n', Fs/2);


%% ------------------------------------------------------------
% 2. FFT dei 7 giunti
% ------------------------------------------------------------

% q_traj_slow è Nx7
% La trasponiamo per ottenere 7xN

Y = fft(q_traj_slow');

% Spettro a due lati normalizzato
P2 = abs(Y/N);

% Spettro monolatero
P1 = P2( 1:floor(N/2)+1,:);

% Correzione dello spettro monolatero
if rem(N,2) == 0
    % N pari: non si raddoppiano DC e Nyquist
    P1(2:end-1,:) = 2*P1(2:end-1,:);
else
    % N dispari: si raddoppiano tutti tranne DC
    P1(2:end,:) = 2*P1(2:end,:);
end

% Asse delle frequenze [Hz]
f = Fs*(0:floor(N/2))/N;

% Asse delle frequenze [rad/s]
w = 2*pi*f;


%% ------------------------------------------------------------
% 3. Normalizzazione rispetto al picco di ciascun giunto
% ------------------------------------------------------------

P1_norm = P1; % ./ max(P1, [], 1);

% Conversione in dB
P1_dB = 20*log10(P1_norm);

% Evita -Inf numerici
P1_dB(~isfinite(P1_dB)) = -Inf;


%% ------------------------------------------------------------
% 4. Calcolo della frequenza a -20 dB
%
% Si cerca l'ultima frequenza per cui lo spettro è ancora
% sopra -20 dB rispetto al picco.
%
% NOTA:
% eventuali piccoli picchi isolati ad alta frequenza possono
% rendere questa definizione sensibile al leakage.
% ------------------------------------------------------------

f20 = nan(1,7);
w20 = nan(1,7);

for j = 1:7

    % Escludiamo DC
    spectrum_dB = P1_dB(2:end,j);
    f_noDC = f(2:end);

    % Frequenze sopra la soglia -20 dB
    idx = find(spectrum_dB >= -20);

    if ~isempty(idx)
        % Ultima frequenza sopra -20 dB
        idx20 = idx(end);

        f20(j) = f_noDC(idx20);
        w20(j) = 2*pi*f20(j);
    end

end


%% ------------------------------------------------------------
% 5. Calcolo di f99
%
% f99 = frequenza sotto la quale è contenuto il 99%
% dell'energia spettrale.
%
% IMPORTANTE:
% la componente DC viene esclusa, perché per una traiettoria
% di posizione non vogliamo che il valore medio domini
% artificialmente il calcolo della banda dinamica.
% ------------------------------------------------------------

f99 = nan(1,7);
w99 = nan(1,7);

% Per salvare la cumulata energetica
E_cum_norm = zeros(length(f)-1,7);

for j = 1:7

    % Escludiamo la componente DC
    P = P1(2:end,j);

    % Energia spettrale
    E = P.^2;

    % Energia cumulativa
    E_cum = cumsum(E);

    % Normalizzazione 0...1
    E_cum_norm(:,j) = E_cum / E_cum(end);

    % Primo punto che raggiunge il 99%
    idx99 = find(E_cum_norm(:,j) >= 0.99, 1, 'first');

    if ~isempty(idx99)
        f99(j) = f(idx99+1);
        w99(j) = 2*pi*f99(j);
    end

end


%% ------------------------------------------------------------
% 6. Tabella dei risultati
% ------------------------------------------------------------

Joint = (1:7)';

Results = table( ...
    Joint, ...
    f99', ...
    w99', ...
    f20', ...
    w20', ...
    'VariableNames', ...
    {'Joint','f99_Hz','w99_rad_s','f20_Hz','w20_rad_s'});


fprintf('\n');
fprintf('============================================\n');
fprintf(' RISULTATI SPETTRALI\n');
fprintf('============================================\n');

disp(Results);


%% ------------------------------------------------------------
% 7. Frequenza massima considerando tutti i giunti
% ------------------------------------------------------------

f99_max = max(f99);
w99_max = 2*pi*f99_max;

f20_max = max(f20);
w20_max = 2*pi*f20_max;

fprintf('--------------------------------------------\n');
fprintf('Valori massimi tra i 7 giunti\n');
fprintf('--------------------------------------------\n');

fprintf('f99,max  = %.4f Hz\n', f99_max);
fprintf('w99,max  = %.4f rad/s\n', w99_max);

fprintf('f-20dB,max = %.4f Hz\n', f20_max);
fprintf('w-20dB,max = %.4f rad/s\n', w20_max);

fprintf('============================================\n');


%% ------------------------------------------------------------
% 8. Plot dello spettro normalizzato in dB
% ------------------------------------------------------------

figure;

semilogx( ...
    w(2:end), ...
    P1_dB(2:end,:), ...
    'LineWidth', 1.2);

hold on;

% Soglie
yline( ...
    -20, '--r', ...
    'Soglia -20 dB (10%%)', ...
    'LineWidth', 1.5, ...
    'LabelHorizontalAlignment', 'left');

yline( ...
    -40, ':k', ...
    'Soglia -40 dB (1%%)', ...
    'LineWidth', 1.2, ...
    'LabelHorizontalAlignment', 'left');

% Linee verticali a f99
for j = 1:7
    if ~isnan(w99(j))
        xline( ...
            w99(j), ':', ...
            sprintf('q_%d f_{99}',j), ...
            'LabelOrientation','horizontal', ...
            'LabelVerticalAlignment','bottom');
    end
end

grid on;
grid minor;

xlabel('\omega [rad/s]');
ylabel('Ampiezza Normalizzata [dB]');

title('Spettro normalizzato delle traiettorie');

xlim([max(min(w(w>0)),1e-3), 10]);
ylim([-80 5]);

legend( ...
    [ ...
        cellfun(@(x) sprintf('q_%d',x), ...
        num2cell(1:7), ...
        'UniformOutput',false), ...
        {'-20 dB','-40 dB'} ...
    ], ...
    'Location','southwest');


%% ------------------------------------------------------------
% 9. Plot spettro di ampiezza in scala Log-Log
% ------------------------------------------------------------

figure;

loglog( ...
    w(2:end), ...
    P1(2:end,:), ...
    'LineWidth', 1.2);

grid on;
grid minor;

xlabel('\omega [rad/s]');
ylabel('|Q(j\omega)| [rad]');

title('Spettro di ampiezza - Log-Log');

xlim([max(min(w(w>0)),1e-3), 10]);


%% ------------------------------------------------------------
% 10. Plot spettro in dB non normalizzato
% ------------------------------------------------------------

figure;

semilogx( ...
    w(2:end), ...
    20*log10(P1(2:end,:)), ...
    'LineWidth', 1.2);

grid on;
grid minor;

xlabel('\omega [rad/s]');
ylabel('Ampiezza [dB]');

title('Spettro di ampiezza');

xlim([max(min(w(w>0)),1e-3), 10]);


%% ------------------------------------------------------------
% 11. Plot della cumulata energetica
%
% Questo è il grafico più utile per verificare f99.
% ------------------------------------------------------------

figure;

plot( ...
    f(2:end), ...
    E_cum_norm, ...
    'LineWidth', 1.2);

hold on;

yline( ...
    0.99, '--r', ...
    '99% energia', ...
    'LineWidth', 1.5);

% Linee verticali sui rispettivi f99
for j = 1:7
    if ~isnan(f99(j))
        xline( ...
            f99(j), ':', ...
            sprintf('q_%d: %.2f Hz',j,f99(j)), ...
            'LabelOrientation','horizontal', ...
            'LabelVerticalAlignment','bottom');
    end
end

grid on;
grid minor;

xlabel('f [Hz]');
ylabel('Energia cumulativa normalizzata');

title('Energia spettrale cumulativa');

ylim([0 1.02]);

legend( ...
    [ ...
        cellfun(@(x) sprintf('q_%d',x), ...
        num2cell(1:7), ...
        'UniformOutput',false), ...
        {'99%'} ...
    ], ...
    'Location','southeast');


%% ------------------------------------------------------------
% 12. Plot della cumulata energetica in funzione di omega
% ------------------------------------------------------------

figure;

plot( ...
    w(2:end), ...
    E_cum_norm, ...
    'LineWidth', 1.2);

hold on;

yline( ...
    0.99, '--r', ...
    '99% energia', ...
    'LineWidth', 1.5);

grid on;
grid minor;

xlabel('\omega [rad/s]');
ylabel('Energia cumulativa normalizzata');

title('Energia spettrale cumulativa');

ylim([0 1.02]);

xlim([max(min(w(w>0)),1e-3), 10]);


%% ------------------------------------------------------------
% 13. Salvataggio opzionale dei risultati
% ------------------------------------------------------------

% Uncomment se vuoi salvare la tabella:
%
% writetable(Results, 'spectral_analysis_results.csv');
