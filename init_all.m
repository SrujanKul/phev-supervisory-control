% loads all parameters and maps for HEV_330e.slx
clear; clc;
engine_parameters;

eng = engine_map(eng);

%% battery, cell data scaled to the pack
c5 = load(batt.datafile);
c5 = c5.batt;
Np = batt.C_rated/interp2(c5.cap_max.curr, c5.cap_max.temp, c5.cap_max.cap_max, 7, 25);
batt.cap.temp = c5.cap_max.temp;
batt.cap.curr = c5.cap_max.curr*Np;
batt.cap.Q    = c5.cap_max.cap_max*Np;
batt.voc.temp = c5.voc.temp;
batt.voc.soc  = c5.voc.soc;
batt.voc.V    = batt.Ns*c5.voc.voc;

% resistance: 0.15 ohm at 25 C, temperature trend from the cell
r_dis = interp1(c5.r_int_dis.soc, c5.r_int_dis.r_int', 0.5);
r_chg = interp1(c5.r_int_chg.soc, c5.r_int_chg.r_int', 0.5);
r_ref = interp1(c5.r_int_dis.temp, r_dis, 25);
batt.rdis.temp = c5.r_int_dis.temp;
batt.rdis.soc  = c5.r_int_dis.soc;
batt.rdis.R    = batt.R_ref*r_dis(:)/r_ref*ones(1, numel(batt.rdis.soc));
batt.rchg.temp = c5.r_int_chg.temp;
batt.rchg.soc  = c5.r_int_chg.soc;
batt.rchg.R    = batt.R_ref*r_chg(:)/r_ref*ones(1, numel(batt.rchg.soc));

%% motor
rpm = 0:100:mot.rpm_max;
w = rpm*2*pi/60;
mot.Tmax.rpm = rpm;
mot.Tmax.T   = min(mot.T_peak, mot.P_max./w);
mot.Tgen.rpm = rpm;
mot.Tgen.T   = -min(mot.Tmax.T, mot.P_regen./w).*min(1, rpm/mot.rpm_fade);
mot.loss.rpm = 0:250:mot.rpm_max;
mot.loss.T   = -mot.T_peak:5:mot.T_peak;
[Tg, Wg] = meshgrid(mot.loss.T, mot.loss.rpm*2*pi/60);
mot.loss.P = mot.kc*Tg.^2 + mot.ki*Wg + mot.kw*Wg.^3 + mot.C0*(Tg ~= 0);

%% drive cycle
d = load(cyc.file);
cyc.t = d.time_in_s(:);
cyc.v = d.velocity_in_mph(:)*0.44704;
cyc.t_end = cyc.t(end);
spd_profile = [cyc.t, cyc.v];

%% supervisor
ctrl.Ts     = 0.01;
ctrl.eta_dl = trans.efficiency*fd.efficiency;
ctrl.r      = whl.radius;
ctrl.tau_P  = 5;            % power filter [s]

ctrl.soc_max     = 0.98;    % no regen above this
ctrl.soc_chg_max = 0.95;    % no engine charging above this
ctrl.soc_cs      = 0.20;    % start charge sustaining
ctrl.soc_cs_end  = 0.24;
ctrl.soc_min     = 0.15;
ctrl.soc_min_off = 0.17;

% engine on / off
ctrl.P_on     = 15e3;
ctrl.P_off    = 8e3;
ctrl.P_on_cs  = 10e3;
ctrl.P_off_cs = 5e3;
ctrl.v_on     = 70/3.6;
ctrl.v_off    = 60/3.6;
ctrl.v_stop   = 0.5;
ctrl.k_mot    = 0.90;
ctrl.rpm_K0   = 1200;

ctrl.T_chg     = 100;       % max charging torque [Nm]
ctrl.T_chg_min = 10;
ctrl.P_rgn_min = 2000;
ctrl.Te_frac   = 0.90;
ctrl.k_store   = 0.80;
ctrl.CS_init   = 0;

% best efficiency torque, middle of the band within 2% of min BSFC
Topt = zeros(size(eng.fuel.rpm));
for j = 1:numel(eng.fuel.rpm)
    b = eng.bsfc(j,:);
    band = eng.fuel.T(b <= 1.02*min(b));
    Topt(j) = (min(band) + max(band))/2;
end
Topt = min(movmean(Topt, 5), 0.9*eng.Tmax.T);

ctrl.rpm    = mot.Tmax.rpm;
ctrl.Tm_max = mot.Tmax.T;
ctrl.Tm_gen = mot.Tgen.T;
ctrl.Te_max = interp1(eng.Tmax.rpm, eng.Tmax.T, ctrl.rpm, 'nearest', 'extrap');
ctrl.Te_opt = interp1(eng.Tmax.rpm, Topt, ctrl.rpm, 'nearest', 'extrap');

%% shift maps, offset for up and down shifts
ctrl.shift.v      = 0:0.5:65;
ctrl.shift.pedal  = 0:0.05:1;
ctrl.shift.t_hold = 1.0;
G = gear_map(ctrl, eng, mot, whl, fd, trans);
[nP, nV] = size(G);
for i = 1:nP
    for j = 1:nV
        ctrl.shift.up(i,j) = G(min(i+1, nP), max(j-4, 1));
        ctrl.shift.dn(i,j) = G(max(i-1, 1), min(j+4, nV));
    end
end

clearvars -except veh whl eng k0 batt mot trans fd drv cyc ctrl spd_profile
