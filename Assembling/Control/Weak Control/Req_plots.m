%% ARM
% Isolate Arm channels for sequential tuning (Include the new Error Outport!)
arm_in_idx  = [ref_arm, disturb_arm u_arm]; % 2 ex + 1 control
arm_out_idx = [q_arm, torque_arm, err_arm, pid_arm_inputs]; % 3ex + 1 control
G_arm_isolated = G_array(arm_out_idx, arm_in_idx);

load("K_arm_tuned2.mat");

% --- BUILD GAINS ---
% logical(eye(7)) forces strictly decentralized control (only 7 tunable parameters each)
Kp_Arm = tunableGain('Kp_Arm', eye(7)); 
Kp_Arm.Gain.Free = logical(eye(7));
Kp_Arm.Gain.Value = K_arm_tuned.D(1:7,1:7);

Ki_Arm = tunableGain('Ki_Arm', eye(7)); 
Ki_Arm.Gain.Free = logical(eye(7));
Ki_Arm.Gain.Value = K_arm_tuned.D(1:7,8:14);

Kd_Arm = tunableGain('Kd_Arm', eye(7)); 
Kd_Arm.Gain.Free = logical(eye(7));
Kd_Arm.Gain.Value = K_arm_tuned.D(1:7,15:21);

% s=tf('s');
% 
% % Placing a pole up high to meka a proper controller
% for i =1:7
% tau = Kd_Arm(i,i)/10/Kp_Arm(i,i); % Polo a 20 rad/s (modifica in base al rumore dei tuoi encoder)
% %tau=0.05;
% Fd(i,i)  = 1 / (tau * s + 1);
% end
% 
% Kd_Arm = Kd_Arm * Fd;

% 2. Concatenate into a single 7x21 matrix [Kp, Ki, Kd]
K_Arm_Matrix = [Kp_Arm, Ki_Arm, Kd_Arm];
K_Arm_Matrix.InputName  = pid_arm_inputs;
K_Arm_Matrix.OutputName = u_arm;

% 3. Close the loop via LFT
CL_Arm = lft(G_arm_isolated, K_Arm_Matrix);

% ---------------------------------------------------------
% 1. TRACKING GOAL (Bandwidth of 1 rad/s)
wm = 0.1;
Req_Arm_Track = TuningGoal.Tracking(ref_arm, q_arm, wm);

% ---------------------------------------------------------
% 2. SENSITIVITY GOAL S(s) (Robust Stability)
% Limit transfer function from Ref to Error to a peak of 2.0
W_Sens = makeweight(0.01, wm, 2);
Req_Arm_Sens = TuningGoal.Gain(ref_arm, err_arm, W_Sens);

% ---------------------------------------------------------
% 3. DISTURBANCE REJECTION S_d(s)
% Coherent with bandwidth: tight at low freq (0.01), loose at high freq (10)
W_dist = makeweight(0.015/(5.15*13.5), wm*5e2, 10);
Req_Arm_Dist = TuningGoal.Gain(disturb_arm, q_arm, W_dist);

% ---------------------------------------------------------
% 4. CLASSIC CONTROLLER ROLL-OFF K(s)S(s)
% Replaces MaxLoopGain. Forces the controller to act as a low-pass filter.
%W_ControlEffort = makeweight(10, 5, 0.1);
Req_Control = TuningGoal.Gain(ref_arm, torque_arm, 1500/3.11);

% ---------------------------------------------------------
% 5. Maximum Overshoot. Useful to limit the the collision probability when
% grabbing and placing the tiles

%Req_OS = TuningGoal.Overshoot(ref_arm,q_arm,5);

Req_Step = TuningGoal.StepTracking(ref_arm,q_arm,1/wm);



%% VIEW GOAL ARM
figure()
viewGoal(Req_Control,CL_Arm)
title('S(s)*K(s)')

figure()
viewGoal(Req_Arm_Dist,CL_Arm)
title('D(s)')

figure()
viewGoal(Req_Arm_Sens,CL_Arm)
title('S(s)')

figure()
viewGoal(Req_OS,CL_Arm)
title('OS')

figure()
viewGoal(Req_Step, CL_Arm)
title('Step')

figure()
viewGoal(Req_Control_on_Dist, CL_Arm)
title('U(s)/D(s)')


%% AOCS

load("K_arm_tuned2.mat");
% 1. Lock the tuned arm controller back into the full plant using LFT
G_array_with_arm = lft(G_array, K_arm_tuned); %if I have just computed K_arm_tuned

load("K_aocs_tuned2.mat");

% 2. Create Tunable Diagonal Gains for the base
Kp_AOCS = tunableGain('Kp_AOCS', eye(3));
Kp_AOCS.Gain.Free = logical(eye(3)); 
Kp_AOCS.Gain.Value = K_aocs_tuned.D(1:3,1:3);

Ki_AOCS = tunableGain('Ki_AOCS', eye(3));
Ki_AOCS.Gain.Free = logical(eye(3));
Ki_AOCS.Gain.Value = K_aocs_tuned.D(1:3,4:6);

Kd_AOCS = tunableGain('Kd_AOCS', eye(3));
Kd_AOCS.Gain.Free = logical(eye(3));
Kd_AOCS.Gain.Value = K_aocs_tuned.D(1:3,7:9);

s=tf('s');

% % Placing a pole up high to meka a proper controller
% for i =1:3
% %tau = Kd_AOCS(i,i)/10/Kp_AOCS(i,i); % Polo a 2 rad/s
% tau = 0.05;
% Fd_aocs(i,i)  = 1 / (tau * s + 1);
% end
% 
% Kd_AOCS = Kd_AOCS * Fd_aocs;

% 3. Concatenate into a 3x9 matrix [Kp, Ki, Kd]
K_AOCS_Matrix = [Kp_AOCS, Ki_AOCS, Kd_AOCS];
K_AOCS_Matrix.InputName  = pid_aocs_inputs;
K_AOCS_Matrix.OutputName = u_aocs;

% 4. Close the final ADCS loop via LFT
CL_Full = lft(G_array_with_arm, K_AOCS_Matrix);

% --- ADCS TUNING GOALS ---
wt = 0.01;
Req_AOCS_Track  = TuningGoal.Tracking(ref_aocs, q_aocs, wt);

W_Sens = makeweight(0.01, wt, 2);
Req_AOCS_Sens   = TuningGoal.Gain(ref_aocs, err_aocs, W_Sens);

Req_AOCS_Effort = TuningGoal.Gain(ref_aocs, torque_aocs, 0.82/deg2rad(3)); 

W_dist = makeweight(0.0047, [wm, deg2rad(3)/11], 1);
Req_AOCS_Dist   = TuningGoal.Gain(disturb_aocs, q_aocs, W_dist);

Req_AOCS_Effort_on_Dist = TuningGoal.Gain(disturb_aocs, torque_aocs, 0.82/22);




%% VIEW AOCS GOALS

figure()
viewGoal(Req_AOCS_Effort,CL_Full)
title('S(s)*K(s)')

figure()
viewGoal(Req_AOCS_Dist,CL_Full)
title('D(s)')

figure()
viewGoal(Req_AOCS_Sens,CL_Full)
title('S(s)')

figure()
viewGoal(Req_AOCS_Effort_on_Dist,CL_Full)
title('U(s)/D(s)')

%%

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%


%% High Coupling

% load('K_10DOF_HighlyCoupled.mat')
% % Proportional Gain: Full 10x10 matrix (allows immediate dynamic decoupling)
% Kp_Full = tunableGain('Kp_Full', eye(n_dof)); 
% Kp_Full.Gain.Free = true(n_dof, n_dof);  
% Kp_Full.Gain.Value = K_10DOF_Tuned.D(1:n_dof,1:n_dof);
% 
% % Integral Gain: Block-Diagonal (7x7 Arm, 3x3 Base) to prevent Cross-Windup
% Ki_Full = tunableGain('Ki_Full', eye(n_dof)); 
% Ki_Full.Gain.Free = blkdiag(true(3,3), true(7,7));
% Ki_Full.Gain.Value = K_10DOF_Tuned.D(1:n_dof,n_dof+1:2*n_dof);
% 
% 
% % Derivative Gain: Full 10x10 matrix (compensates Coriolis & inertia cross-terms)
% Kd_Full = tunableGain('Kd_Full', eye(n_dof)); 
% Kd_Full.Gain.Free = true(n_dof, n_dof);
% Kd_Full.Gain.Value = K_10DOF_Tuned.D(1:n_dof,2*n_dof+1:3*n_dof);

% load("K_arm_tuned2.mat")
% load("K_aocs_tuned2.mat")

% Proportional Gain: Full 10x10 matrix (allows immediate dynamic decoupling)
Kp_Full = tunableGain('Kp_Full', eye(n_dof)); 
Kp_Full.Gain.Free = true(n_dof, n_dof);  
Kp_Full.Gain.Value = blkdiag(K_aocs_tuned.D(1:3,1:3), K_arm_tuned.D(1:7,1:7));

% Integral Gain: Block-Diagonal (7x7 Arm, 3x3 Base) to prevent Cross-Windup
Ki_Full = tunableGain('Ki_Full', eye(n_dof)); 
Ki_Full.Gain.Free = blkdiag(true(3,3), true(7,7));
Ki_Full.Gain.Value = blkdiag(K_aocs_tuned.D(1:3,4:6), K_arm_tuned.D(1:7,8:14));


% Derivative Gain: Full 10x10 matrix (compensates Coriolis & inertia cross-terms)
Kd_Full = tunableGain('Kd_Full', eye(n_dof)); 
Kd_Full.Gain.Free = true(n_dof, n_dof);
Kd_Full.Gain.Value = blkdiag(K_aocs_tuned.D(1:3,7:9), K_arm_tuned.D(1:7,15:21));




% Concatenate into a unified monolithic PID [10 outputs x 30 inputs]
% Structure: [ Kp | Ki | Kd ] (Match your specific feedback sign convention)
K_Full_Matrix = [Kp_Full, Ki_Full, Kd_Full];
K_Full_Matrix.InputName  = pid_inputs; 
K_Full_Matrix.OutputName = u;

%K_Full_Matrix = K_10DOF_Tuned.D;

% Close the MIMO feedback loop
CL_Full_Coupled = lft(G_full, K_Full_Matrix);

%% 4. MIMO TUNING GOALS FORMULATION

% --- GOAL 1: MIMO Sensitivity S(s) & Asymmetric Decoupling ---
% Diagonal tracking profiles
W_Sens_arm  = makeweight(0.01, wm_arm,  2.0);
Req_Sens_arm = TuningGoal.Gain(ref_arm, err_arm, W_Sens_arm);
W_Sens_aocs = makeweight(0.01, wt_aocs, 2.0);
Req_Sens_aocs = TuningGoal.Gain(ref_aocs, err_aocs, W_Sens_aocs);

% Off-Diagonal A (Arm Motion -> Base Disturbance)
gain_dc_arm2base   = tol_base_fine   / step_max_arm; % 0.5 deg norm
gain_peak_arm2base = tol_base_wobble / step_max_arm; % 3.0 deg norm
W_Sens_arm2base = makeweight(gain_dc_arm2base, [wm_arm*0.1, (gain_dc_arm2base+gain_peak_arm2base)/2] , gain_peak_arm2base);

% Off-Diagonal B (Wide Base Slew -> Arm Disturbance)
gain_dc_base2arm   = tol_arm_deflect / step_max_aocs;
gain_peak_base2arm = (tol_arm_deflect*10) / step_max_aocs;
W_Sens_base2arm = makeweight(gain_dc_base2arm, [wt_aocs*3,(gain_dc_base2arm+gain_peak_base2arm)/2], gain_peak_base2arm);       %da aggiustare

%Req_Sens_MIMO = TuningGoal.Gain(ref_all, err_all, W_Sens_MIMO);
Req_Sens_base2arm = TuningGoal.Gain(ref_aocs, q_arm, W_Sens_base2arm);
Req_Sens_arm2base = TuningGoal.Gain(ref_arm, q_aocs, W_Sens_arm2base);



% --- GOAL 2: Actuator Effort & RW Cross-Saturation Protection ---
%Gain_Limit = zeros(n_dof, n_dof);
Gain_Limit_aocs   = max_torque_aocs  / step_max_aocs;
Gain_Limit_arm = max_torque_arm / step_max_arm;

Req_Effort_aocs = TuningGoal.Gain(ref_aocs, torque_aocs, Gain_Limit_aocs);
Req_Effort_arm = TuningGoal.Gain(ref_arm, torque_arm, Gain_Limit_arm);


% Cross-Limits: Arm motion must NEVER request > 0.82 Nm from Reaction Wheels
Gain_Limit_aocs_cross  = max_torque_aocs / step_max_arm;
Gain_Limit_arm_cross  = max_torque_arm  / step_max_aocs;

Req_Effort_arm2base = TuningGoal.Gain(ref_arm, torque_aocs, Gain_Limit_aocs_cross);
Req_Effort_base2arm = TuningGoal.Gain(ref_aocs, torque_arm, Gain_Limit_arm_cross);


% PROVA 1
% 1. Filtro di smoothing per l'ingresso (traiettoria morbida di 120s)
tau_filter = 120 / (2*pi);
W_shape = tf(1, [tau_filter 1])^3;
% W_out = Inverso del limite fisico (applicato ai 3 assi AOCS)
W_out = 1 / Gain_Limit_aocs_cross; 
% 3. Creazione dell'obiettivo
Req_Effort_arm2base = TuningGoal.WeightedGain(ref_arm, torque_aocs, W_out, W_shape);

% PROVA 2
w_corner = 2*pi/120;               % fundamental frequency of a T_segment maneuver
W_Effort_arm2base = makeweight(Gain_Limit_aocs_cross, w_corner, 1e3*Gain_Limit_aocs_cross, 0, 3);

Req_Effort_arm2base  = TuningGoal.Gain(ref_arm{4}, torque_aocs, W_Effort_arm2base);

% PROVA 3
slow_down_long;
FFT_traj;
s = tf('s');

% 1. Frequenza di taglio estratta dal grafico normalizzato a -20 dB (T = 120 s)
omega_b = [0.439, 0.23645, 0.3353, 0.5557, 0.523, 0.477, 0.46]; % [rad/s] (banda dinamica del polinomio di 5° grado)
omega_b = [0.1462, 0.079, 0.1115, 0.185, 0.1745, 0.159, 0.153]; % [rad/s] (banda dinamica del polinomio di 5° grado)
omega_b = 0.00865*ones(1,7);

% 2. Inizializzazione array dei requisiti
Req_Effort_arm2base = cell(1, 7);

for j = 1:7
    % Calcolo del bound di guadagno per il giunto j:
    % - Piatto al valore DC_gain_joints(j) per w < omega_b
    % - Sale (+20 dB/dec) oltre omega_b
    % - Si riappiattisce a 10*omega_b (tetto ad alta frequenza per garantire stretta proprietà)
    
    W_Effort_j = DC_gain_joints(j) * (s/omega_b(j) + 1)^3 / (s/(1000*omega_b(j)) + 1)^3;
    W_Effort_j = makeweight(DC_gain_joints(j), omega_b(j), 1e3*DC_gain_joints(j), 0, 3);
    
    
    % Creazione del vincolo H-infinito di guadagno massimo
    Req_Effort_arm2base{j} = TuningGoal.Gain(ref_arm{j}, torque_aocs, W_Effort_j);
    Req_Effort_arm2base{j}.Name = sprintf('Torque_Limit_J%d', j);
end

% 3. Esempio di chiamata a systune:
% [st_opt, fSoft, fHard] = systune(st0, SoftReqs, [HardReqs, Req_Effort]);

% --- GOAL 3: External & Environmental Disturbance Rejection ---

% Satellite LEO environmental disturbance rejection
compliance_env = tol_base_fine / tau_env_max;
Req_Dist_AOCS  = TuningGoal.Gain(disturb_aocs, q_aocs, makeweight(compliance_env, [wt_aocs/3, compliance_env*5],  compliance_env*10));

% Joints Friction
Fs = 0.34;
M_f = @(v) Fc + (Fs-Fc)*1./(1+(v./v_s).^2);
W_dist_arm_friction = makeweight(tol_arm_deflect/M_f(0),[wm_arm/2, tol_arm_deflect/M_f(0.05)], tol_arm_deflect/M_f(0.1));
Req_Dist_Arm_Friction = TuningGoal.Gain(disturb_arm, q_arm, W_dist_arm_friction);


%% VIEWGOALS
figure()
viewGoal(Req_Sens_arm,CL_Full_Coupled)
xlabel('Frequency','FontSize',18,'FontWeight','bold')
ylabel('Singular Values','FontSize',18,'FontWeight','bold')
title('S(s)','FontSize',20,'FontWeight','bold')

figure()
viewGoal(Req_Sens_aocs,CL_Full_Coupled)
xlabel('Frequency','FontSize',18,'FontWeight','bold')
ylabel('Singular Values','FontSize',18,'FontWeight','bold')
title('S(s)','FontSize',20,'FontWeight','bold')

figure()
viewGoal(Req_Sens_arm2base,CL_Full_Coupled)
xlabel('Frequency','FontSize',18,'FontWeight','bold')
ylabel('Singular Values','FontSize',18,'FontWeight','bold')
title('S(s)','FontSize',20,'FontWeight','bold')

figure()
viewGoal(Req_Sens_base2arm,CL_Full_Coupled)
xlabel('Frequency','FontSize',18,'FontWeight','bold')
ylabel('Singular Values','FontSize',18,'FontWeight','bold')
title('S(s)','FontSize',20,'FontWeight','bold')

figure()
viewGoal(Req_Effort_aocs,CL_Full_Coupled)
xlabel('Frequency','FontSize',18,'FontWeight','bold')
ylabel('Singular Values','FontSize',18,'FontWeight','bold')
title('K(s)*S(s)','FontSize',20,'FontWeight','bold')

figure()
viewGoal(Req_Effort_arm,CL_Full_Coupled)
xlabel('Frequency','FontSize',18,'FontWeight','bold')
ylabel('Singular Values','FontSize',18,'FontWeight','bold')
title('K(s)*S(s)','FontSize',20,'FontWeight','bold')

for j= 1:7
figure()
viewGoal(Req_Effort_arm2base{j},CL_Full_Coupled)
xlabel('Frequency','FontSize',18,'FontWeight','bold')
ylabel('Singular Values','FontSize',18,'FontWeight','bold')
title('K(s)*S(s)','FontSize',20,'FontWeight','bold')
end

figure()
viewGoal(Req_Effort_base2arm,CL_Full_Coupled)
xlabel('Frequency','FontSize',18,'FontWeight','bold')
ylabel('Singular Values','FontSize',18,'FontWeight','bold')
title('K(s)*S(s)','FontSize',20,'FontWeight','bold')

figure()
viewGoal(Req_Dist_AOCS,CL_Full_Coupled)
xlabel('Frequency','FontSize',18,'FontWeight','bold')
ylabel('Singular Values','FontSize',18,'FontWeight','bold')
title('Y(s)/D(s)','FontSize',20,'FontWeight','bold')

figure()
viewGoal(Req_Dist_Arm_Friction, CL_Full_Coupled)
xlabel('Frequency','FontSize',18,'FontWeight','bold')
ylabel('Singular Values','FontSize',18,'FontWeight','bold')
title('Y(s)/D(s)','FontSize',20,'FontWeight','bold')
