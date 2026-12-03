function p = antenna_params()
%ANTENNA_PARAMS  ALL the inputs of the VLA reflector chain. The ONLY file to edit.
%
%   p = antenna_params()   returns the parameter struct used by every script.
%
% HOW TO USE
%   1. Change the values below (each group says which steps it affects).
%   2. Run antenna_run_all.m (or the numbered scripts one after the other).
%   Nothing else needs to be edited: geometry, figures, Nastran deck, checks
%   and the SDTlib test all follow from these numbers.
%
% THE CHAIN
%   antenna_1_geometry.m  inverse sizing of the tiling, curved tiles, figures 01-05
%                         -> data/antenna_geometry.mat
%   antenna_2_fem.m       shell mesh, latches, parent node, Nastran deck, SOL 103 run,
%                         figures 20 (model) and 24 (latch section)
%                         -> fem/<job>.bdf, .f06, <job>_sdt.f06, <job>_model.mat
%   antenna_3_check.m     sanity checks of the f06 (mass, CG, mechanisms, frequencies),
%                         figures 21-22                       -> fem/<job>_check.mat
%   antenna_4_sdtlib.m    import in SDTlib + Simulink tests, figure 23
%                         -> simulink/<job>_sdt_clamped.slx, <job>_sdt_hub.slx
%   Optional, run by hand when needed:
%   antenna_fem_verification.m  latch modelling and mesh convergence (figures 25-26)
%   antenna_boom_options.m      boom concepts and RF blockage (figures 10-13)
%
% UNITS: SI everywhere (m, kg, s, N, Pa, N/m, N m/rad).

p = struct();

%% 1. OPTICS (mission)                                      -> all steps
p.optics.D_eq      = 30.0;      % equivalent projected aperture diameter [m]
p.optics.FoverD    = 0.70;      % focal ratio F / D_eq [-]
p.optics.h_c       = 3.0;       % clearance: lowest point of the aperture above the axis [m]
p.optics.freq      = 2.185e9;   % design frequency [Hz] (S band)
p.optics.rmsBudget = 2.9e-3;    % total surface RMS budget [m] (lambda/48, 0.3 dB Ruze)

%% 2. TILING                                                -> all steps
p.tiling.orientation = 'vertex-down';  % 'vertex-down': ONE lowest tile, on the symmetry
                                       %   plane x = 0 (its centre is the parent node P)
                                       % 'flat-bottom': lower edge = a row of k+1 tiles
p.tiling.k_rings  = 5;          % rings of tiles around the centre tile (N = 1+3k(k+1));
                                %   'auto' = smallest k whose tiles fit the fairing
p.tiling.k_trade  = 3:7;        % rings compared in the trade-off figure 01
p.tiling.gap      = 0.020;      % gap between facing tile edges, in the tiling plane [m]

%% 3. LAUNCHER                                              -> step 1 (choice of k)
p.launcher.D_fairing  = 4.5;    % usable fairing diameter [m]
p.launcher.stowMargin = 0.5;    % diameter kept free for grapple fixture, release, envelope [m]

%% 4. SANDWICH TILE (CFRP skins + aluminium honeycomb)      -> steps 1 (mass), 2-4
p.tile.t_skin   = 0.60e-3;      % thickness of ONE skin [m]
p.tile.E_skin   = 65e9;         % in-plane modulus of the quasi-isotropic skin [Pa]
p.tile.nu_skin  = 0.30;         % Poisson ratio of the skin [-]
p.tile.rho_skin = 1600;         % skin density [kg/m^3]
p.tile.t_core   = 22e-3;        % honeycomb thickness [m]
p.tile.rho_core = 40;           % honeycomb density [kg/m^3]
p.tile.G_core   = 200e6;        % honeycomb transverse shear moduli G13 = G23 [Pa]
p.tile.E_core   = 1e6;          % honeycomb in-plane modulus (negligible) [Pa]
p.tile.nsm      = 0.90;         % non-structural mass: adhesive, inserts, close-outs,
                                %   reflective coating, thermal hardware [kg/m^2]

%% 5. LATCHES: ONE per shared edge, at mid-edge             -> steps 2-4
%                 across gap   along edge   normal  | twist  fold   drilling
p.latch.K = [1e7,        1e7,         1e7,      1e4,   1e4,   1e4];   % [N/m x3 | N m/rad x3]
p.latch.mass             = 0.90;    % mass of one latch mechanism (both halves) [kg]
p.latch.bracketHalfWidth = 0.30;    % edge length tied to the latch on each side of the
                                    %   mid-edge node (latch bracket), rounded to whole
                                    %   elements [m]. It sets the joint stiffness: see
                                    %   antenna_fem_verification.m (study 3)

%% 6. INTERFACE: parent node P = centre of the lowest tile  -> steps 2-4
p.interface.fittingRadius = 0.30;   % radius of the rigid fitting around P (future boom),
                                    %   rounded to whole rings of elements [m]

%% 7. MESH                                                  -> steps 2-4
p.mesh.nSub = 6;                % elements along each tile side (EVEN, >= 4).
                                %   6 -> 0.30 m elements; checked by antenna_fem_verification.m

%% 8. NASTRAN ANALYSIS                                      -> step 2
p.analysis.nModes     = 40;     % normal modes extracted (EIGRL)
p.analysis.runNastran = true;   % false: only write the deck
p.analysis.memory     = '2gb';
p.analysis.nastranExe = 'C:\Program Files\MSC.Software\MSC_Nastran\2022.2\bin\nastran.exe';

%% 9. SDTlib TEST                                           -> step 4
p.sdt.nModes   = 40;            % flexible modes used by SDTlib (<= p.analysis.nModes)
p.sdt.damping  = 0.005;         % modal damping ratio (SPEC_FASE1: 0.5 %)
p.sdt.busMass  = 4000;          % test mass: rigid bus [kg]
p.sdt.busSide  = 2.4;           % side of the bus cube [m]
p.sdt.busCentre = [0; -1.5; 0]; % bus centre in the FEM frame (origin = P) [m]
p.sdt.Fstep    = 10;            % clamped test: step force on the top tile, along its normal [N]
p.sdt.tSimClamped = 300;        % clamped test: simulated time [s]
p.sdt.Tpulse   = [10; 0; 0];    % bus test: torque pulse on the bus [N m]
p.sdt.tPulse   = [1, 3];        % bus test: pulse start / end [s]
p.sdt.tSimBus  = 600;           % bus test: simulated time [s]

%% 10. OPTIONAL STUDIES                                     -> antenna_fem_verification.m
p.studies.nSubList = [6 12 18];      % meshes of the convergence study: multiples of 6 keep
                                     %   the latch bracket and the fitting at the same size
p.studies.nModesCompared = 20;       % modes compared
p.studies.bracketList = [0.15 0.30 0.45];  % latch bracket half-widths of study 3 [m]
p.studies.nSubBracket = 12;          % mesh used for study 3

%% 11. OUTPUT
p.out.saveFigures = true;

%% 12. ADVANCED MODELLING CHOICES (keep the defaults; see antenna_fem_verification.m)
p.fem.nodeSurface = 'face';     % 'face': shell nodes ON the paraboloid = reflecting face of
                                %   the front skin; laminate behind them (PCOMP Z0 = -t_tot).
                                % 'mid' : nodes on the mid-surface, 11.6 mm behind the paraboloid.
p.fem.latchLevel  = 'mid';      % 'mid' : latch nodes at mid-thickness -> the latch forces act
                                %   in the mid-plane of the sandwich (no spurious moment).
                                % 'face': latch nodes on the reflecting face (eccentric, wrong).
p.fem.K6ROT       = 100;        % drilling stiffness parameter of the shells (PARAM,K6ROT)

%% DERIVED QUANTITIES (do not edit)
p.optics.F        = p.optics.FoverD*p.optics.D_eq;          % focal length [m]
p.optics.lambda   = 299792458/p.optics.freq;                % wavelength [m]
p.optics.A_target = pi*p.optics.D_eq^2/4;                   % projected area of the D_eq disc [m^2]
p.launcher.stowLimit = p.launcher.D_fairing - p.launcher.stowMargin;
p.tile.t_tot      = 2*p.tile.t_skin + p.tile.t_core;        % sandwich thickness [m]
p.tile.arealMass  = 2*p.tile.t_skin*p.tile.rho_skin + p.tile.t_core*p.tile.rho_core + p.tile.nsm;
p.tile.D_bend     = p.tile.E_skin*p.tile.t_skin*(p.tile.t_core + p.tile.t_skin)^2/2/(1 - p.tile.nu_skin^2);
p.analysis.jobName = ['antenna_' strrep(sprintf('%gm', p.optics.D_eq), '.', 'p')];  % antenna_30m.bdf, ...

root = fileparts(mfilename('fullpath'));
p.dir.root     = root;
p.dir.data     = fullfile(root, 'data');
p.dir.fem      = fullfile(root, 'fem');
p.dir.figures  = fullfile(root, 'figures');
p.dir.simulink = fullfile(root, 'simulink');
p.dir.verification = fullfile(root, 'fem', 'verification');
p.dir.sdtlib   = fullfile(root, '..', 'SDTLIB_V1_10_R2020b');
p.dir.shim     = fullfile(root, 'tools', 'nastran_shim', 'nastran_comspec_shim.exe');
p.file.geometry = fullfile(p.dir.data, 'antenna_geometry.mat');

% basic consistency of the inputs
assert(any(strcmp(p.tiling.orientation, {'vertex-down', 'flat-bottom'})), 'Unknown tiling orientation.');
assert(mod(p.mesh.nSub, 2) == 0 && p.mesh.nSub >= 4, 'p.mesh.nSub must be even and >= 4.');
assert(p.sdt.nModes <= p.analysis.nModes, 'p.sdt.nModes cannot exceed p.analysis.nModes.');
assert(any(strcmp(p.fem.nodeSurface, {'face', 'mid'})) && any(strcmp(p.fem.latchLevel, {'mid', 'face'})), ...
       'Unknown p.fem option.');
end
