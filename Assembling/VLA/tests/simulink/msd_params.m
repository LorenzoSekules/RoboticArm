%MSD_PARAMS Parametri del sistema massa-molla-smorzatore (modello msd.slx).
%   m*x'' + c*x' + k*x = F,   gradino di forza F_step applicato a t = 0.

msd_m      = 1;     % massa [kg]
msd_k      = 100;   % rigidezza della molla [N/m]
msd_c      = 2;     % coefficiente di smorzamento [N*s/m]
msd_F_step = 10;    % ampiezza del gradino di forza [N]
msd_x0     = 0;     % spostamento iniziale [m]
msd_v0     = 0;     % velocita' iniziale [m/s]
msd_t_end  = 5;     % durata della simulazione [s]
