% parameters of the 330e model. Values without a comment on their origin are BMW data sheet numbers or
% assumptions, see the parameter notes in README.md

%% Vehicle
veh.mass   = 1910;     % kg
veh.g      = 9.81;
veh.rho    = 1.21;     % kg/m^3
veh.Cd     = 0.25;
veh.A      = 2.23;     % m^2
veh.w_base = 2.851;    % m
veh.h_cg   = 0.52;     % m
veh.front_weight_ratio = 0.50;
veh.grade  = 0;
veh.v0     = 0;

%% Wheels (225/45 R18)
whl.radius  = 0.97*(18*0.0254 + 2*0.225*0.45)/2;   % m
whl.Crr     = 0.010;
whl.mu      = 1.0;
whl.inertia = 1.0;     % kg m^2
whl.F_acc_max = whl.mu*veh.mass*veh.g*(1 - veh.front_weight_ratio)/(1 - whl.mu*veh.h_cg/veh.w_base);   % N
whl.F_dec_max = whl.mu*veh.mass*veh.g;                                                                % N

%% Engine (B48)
eng.bore     = 0.0820;   % m
eng.stroke   = 0.0946;   % m
eng.num_cyl  = 4;
eng.CR       = 11.0;
eng.P_rated  = 135e3;    % W
eng.T_rated  = 300;      % Nm
eng.rpm_idle = 800;
eng.rpm_redline = 6500;
eng.inertia  = 0.12;     % kg m^2
eng.LHV      = 44e6;     % J/kg
eng.AFR      = 14.6;
eng.rho_fuel = 0.74;     % kg/L
eng.R_air    = 287;
eng.T_int    = 320;      % K
eng.MAP_max  = 300e3;    % Pa
eng.p3_p2    = 1.10;
eng.gamma    = 1.30;
eng.CR_ref   = 10;
eng.T_lowend.rpm = [800 1000 1350];
eng.T_lowend.T   = [180 220 300];
eng.datafile = 'data/Fall2026_Part_3.mat';   % course engine maps, not in the repo

%% K0 clutch
k0.rpm_close = 1100;
k0.rpm_open  = 1000;
k0.w_idle    = eng.rpm_idle*2*pi/60;   % rad/s

%% Battery
batt.C_rated   = 58.0;     % Ah
batt.R_ref     = 0.15;     % ohm
batt.Ns        = 110;
batt.temp      = 25;       % C
batt.soc_init  = 0.96;
batt.I_dis_max = 600;      % A
batt.I_chg_max = -150;     % A
batt.P_dis_max = 158e3;    % W
batt.P_chg_max = 50e3;     % W
batt.P_aux     = 400;      % W
batt.datafile  = 'data/HW05_data_2026.mat';   % course cell data, not in the repo

%% Motor
mot.P_max    = 80e3;       % W
mot.T_peak   = 265;        % Nm
mot.rpm_max  = 7000;
mot.inertia  = 0.04;       % kg m^2
mot.P_regen  = 20e3;       % W
mot.rpm_fade = 500;
mot.kc = 0.06;             % loss = kc*T^2 + ki*w + kw*w^3 + C0
mot.ki = 1.2;
mot.kw = 4.0e-6;
mot.C0 = 1000;

%% Transmission and final drive
trans.gear       = 1:8;
trans.ratio      = [4.714 3.143 2.106 1.667 1.285 1.000 0.839 0.667];
trans.efficiency = 0.97;
trans.inertia    = 0.01;
fd.ratio      = 3.231;
fd.efficiency = 0.95;
fd.inertia    = 0.03;

%% Driver PID (speed error [m/s] -> pedal, -1 to 1)
drv.Kp = 0.357074282697074;
drv.Ki = 0.63070103043108;
drv.Kd = 0.00678124564612416;
drv.N  = 36.46824066771;

cyc.file = 'data/FTP_drive_cycle_speed_profile.mat';
