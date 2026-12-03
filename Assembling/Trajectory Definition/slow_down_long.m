load("best_trajectory_def.mat")

T_normal = 12*10;
T_long = 36*10;
numSamples = 241;

t_stasi = 50;

traj_options_normal = struct();
traj_options_normal.totalTime = T_normal;
traj_options_normal.numSamples = numSamples*10;

traj_options_long = struct();
traj_options_long.totalTime = T_long;
traj_options_long.numSamples = numSamples*10;

t_vec_slow = [];
q_traj_slow = [];
qd_traj_slow = [];
qdd_traj_slow = [];

t_offset = 0;

segment_length = numSamples - 1;   % 240

for i_seg = 1:(length(q_traj)-1)/segment_length

    % Start_from_Zero is segment 1; segments i_seg = 4, 8, 12, ... are 5, 9, 13, ...
    if mod(i_seg, 3) == 0
        traj_options_segment = traj_options_long;
    else
        traj_options_segment = traj_options_normal;
    end

    % ---> Starting from zeros: Do that for as the control is built by multiplying Kp to the measure and not the erro, so I have to avoid big initial steps <---
    if i_seg == 1, [t_vec_slow, q_traj_slow, qd_traj_slow, qdd_traj_slow, t_offset] = Start_from_Zero(q_traj(:,1), traj_options_long); end
    % ---> Iniezione 50s di stasi alla fine dei segmenti 2, 5, 8... <---
    if mod(i_seg - 2, 3) == 0, [t_vec_slow, q_traj_slow, qd_traj_slow, qdd_traj_slow, t_offset] = Genera_Stasi(t_vec_slow, q_traj_slow, qd_traj_slow, qdd_traj_slow, t_stasi); end
    
    idx_start = (i_seg-1)*segment_length + 1;
    idx_end   = idx_start + segment_length;

    q_start = q_traj(:, idx_start);
    q_goal  = q_traj(:, idx_end);

    [t_seg, q_seg, qd_seg, qdd_seg] = trajectoryGeneration( ...
        q_start, q_goal, traj_options_segment);

    if i_seg > 1
        t_seg   = t_seg(2:end);
        q_seg   = q_seg(:,2:end);
        qd_seg  = qd_seg(:,2:end);
        qdd_seg = qdd_seg(:,2:end);
    end

    t_vec_slow = [t_vec_slow, t_seg + t_offset];
    q_traj_slow = [q_traj_slow, q_seg];
    qd_traj_slow = [qd_traj_slow, qd_seg];
    qdd_traj_slow = [qdd_traj_slow, qdd_seg];

    t_offset = t_vec_slow(end);
end


Arm_angles.time = t_vec_slow;
Arm_angles.signals.values = q_traj_slow';
Arm_angles.signals.dimensions = 7;


%% PLOT
% In this context, discontinuity means an unexpected sample-to-sample spike
% in joint position/velocity/acceleration. For redundant robots, moderate
% joint variations are normal; only values above clear thresholds are flagged.

joint_labels = {'q_1', 'q_2', 'q_3', 'q_4', 'q_5', 'q_6', 'q_7'};
colors = lines(7);

% Figure 1: Joint positions (all 7 joints)
figure('Color', 'w', 'Name', 'Joint Positions', 'NumberTitle', 'off');
hold on;
for j = 1:7
    plot(t_vec_slow, q_traj_slow(j, :), 'LineWidth', 3, 'Color', colors(j, :), 'DisplayName', joint_labels{j});
end
grid on;
xlabel('Time [s]');
ylabel('q [rad]');
title('Joint Positions q(t)');
legend('Location', 'eastoutside');
xlim([t_vec_slow(1), t_vec_slow(end)]);

% Figure 2: Joint velocities (all 7 joints)
figure('Color', 'w', 'Name', 'Joint Velocities', 'NumberTitle', 'off');
hold on;
for j = 1:7
    plot(t_vec_slow, qd_traj_slow(j, :), 'LineWidth', 3, 'Color', colors(j, :), 'DisplayName', joint_labels{j});
end
grid on;
xlabel('Time [s]');
ylabel('qdot [rad/s]');
title('Joint Velocities qdot(t)');
legend('Location', 'eastoutside');
xlim([t_vec_slow(1), t_vec_slow(end)]);

% Figure 3: Joint accelerations (all 7 joints)
figure('Color', 'w', 'Name', 'Joint Accelerations', 'NumberTitle', 'off');
hold on;
for j = 1:7
    plot(t_vec_slow, qdd_traj_slow(j, :), 'LineWidth', 3, 'Color', colors(j, :), 'DisplayName', joint_labels{j});
end
grid on;
xlabel('Time [s]');
ylabel('qddot [rad/s^2]');
title('Joint Accelerations qddot(t)');
legend('Location', 'eastoutside');
xlim([t_vec_slow(1), t_vec_slow(end)]);


% Figure 4: Norm of Joint Velocities ||qdot(t)||
% Calcola la norma L2 colonna per colonna (su tutti e 7 i giunti contemporaneamente)
norm_qd = sqrt(sum(qd_traj_slow.^2, 1)); 

figure('Color', 'w', 'Name', 'Joint Velocity Norm', 'NumberTitle', 'off');
plot(t_vec_slow, norm_qd, 'LineWidth', 1.5, 'Color', [0.07, 0.62, 0.45]); % Color Ottanio/Smeraldo
grid on;
xlabel('Time [s]');
ylabel('||qdot|| [rad/s]');
title('Norm of Joint Velocities ||qdot(t)||');
xlim([t_vec_slow(1), t_vec_slow(end)]);

% Discontinuity metrics at sample level.
delta_q = diff(q_traj_slow, 1, 2);
delta_qd = diff(qd_traj_slow, 1, 2);
delta_qdd = diff(qdd_traj_slow, 1, 2);

max_pos_jump = max(abs(delta_q), [], 2);
max_vel_jump = max(abs(delta_qd), [], 2);
max_acc_jump = max(abs(delta_qdd), [], 2);

global_max_pos = max(max_pos_jump);
global_max_vel = max(max_vel_jump);
global_max_acc = max(max_acc_jump);

% Thresholds for significant discontinuity detection.
pos_thresh = 1e-2;
vel_thresh = 1e-1;
acc_thresh = 1;

has_pos_disc = any(max_pos_jump > pos_thresh);
has_vel_disc = any(max_vel_jump > vel_thresh);
has_acc_disc = any(max_acc_jump > acc_thresh);

if has_pos_disc || has_vel_disc || has_acc_disc
    fprintf('Warning: discontinuities detected in trajectory. Max |Delta q|=%.3e, Max |Delta qdot|=%.3e, Max |Delta qddot|=%.3e\n', ...
        global_max_pos, global_max_vel, global_max_acc);
else
    fprintf('Trajectory is smooth: no significant discontinuities detected. Max |Delta q|=%.3e, Max |Delta qdot|=%.3e, Max |Delta qddot|=%.3e\n', ...
        global_max_pos, global_max_vel, global_max_acc);
end


%% FCT

function [t, q, qd, qdd] = trajectoryGeneration(q_start, q_goal, options)
% TRAJECTORYGENERATION Minimum-jerk quintic interpolation in joint space.
%
% q(t) = q_start + (q_goal - q_start) s(t), with
% s(t) = 10 tau^3 - 15 tau^4 + 6 tau^5, tau = t/T.

T = options.totalTime;
n_samples = options.numSamples;

t = linspace(0, T, n_samples);
tau = t / T;

s = 10 * tau.^3 - 15 * tau.^4 + 6 * tau.^5;
s_dot = (30 * tau.^2 - 60 * tau.^3 + 30 * tau.^4) / T;
s_ddot = (60 * tau - 180 * tau.^2 + 120 * tau.^3) / (T^2);

delta_q = q_goal - q_start;
q = q_start + delta_q * s;
qd = delta_q * s_dot;
qdd = delta_q * s_ddot;

end

function [t_acc, q_acc, qd_acc, qdd_acc, t_off] = Start_from_Zero(q_target, options)
    % 1. Genera la traiettoria da zero al primo target
    q_zero = zeros(size(q_target));
    [t, q, qd, qdd] = trajectoryGeneration(q_zero, q_target, options);
    
    % 2. Restituisce i vettori "pre-seminati" scartando l'ultimo campione, 
    %    così il normale i_seg=1 si aggancerà in modo perfettamente continuo.
    t_acc   = t(1:end-1);
    q_acc   = q(:, 1:end-1);
    qd_acc  = qd(:, 1:end-1);
    qdd_acc = qdd(:, 1:end-1);
    
    % 3. Imposta l'offset temporale per far partire il segmento 1 al momento giusto
    t_off   = t(end);
end

function [t_out, q_out, qd_out, qdd_out, t_off] = Genera_Stasi(t_in, q_in, qd_in, qdd_in, durata_s)
    % 1. Calcola il dt leggendo gli ultimi due campioni passati
    dt = t_in(end) - t_in(end-1);
    n_steps = round(durata_s / dt);

    % 2. Crea i vettori di stasi
    t_pausa = t_in(end) + (1 : n_steps) * dt;
    zeros_mat = zeros(size(q_in, 1), n_steps);

    % 3. Concatena e restituisce
    t_out   = [t_in, t_pausa];
    q_out   = [q_in, repmat(q_in(:, end), 1, n_steps)]; % Posizione d'angolo bloccata
    qd_out  = [qd_in, zeros_mat];                       % Velocità 0
    qdd_out = [qdd_in, zeros_mat];                      % Accelerazione 0
    
    t_off   = t_out(end);
end