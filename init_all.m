% loads everything HEV_330e.slx needs: parameters, engine/battery/motor maps, drive cycle, controller
clear; clc;
engine_parameters;

%% engine maps: sweep intake pressure at each speed, extended to boost
% volumetric and thermal efficiency come from the course maps, scaled to the B48 (stroke, CR 11)
d = load(eng.datafile);
veRPM = double(d.vol_eff_RPM(1,:));   veMAP = double(d.vol_eff_MAP_in_Pa(:,1));
thRPM = double(d.Thermo_eff_RPM(1,:));   thAir = d.Thermo_eff_cyl_air_in_kg(:,1);
Vc = pi/4*eng.bore^2*eng.stroke;
Vd = eng.num_cyl*Vc;
eta_scale = (1 - eng.CR^(1-eng.gamma))/(1 - eng.CR_ref^(1-eng.gamma));   % CR 10 -> 11

rpm = eng.rpm_idle:100:eng.rpm_redline;
MAP = 0:2500:eng.MAP_max;
T  = NaN(numel(MAP), numel(rpm));
mf = NaN(numel(MAP), numel(rpm));
for j = 1:numel(rpm)
    N = rpm(j);
    FMEP = 0.97 + 0.15*(N/1000) + 0.05*(N/1000)^2;
    for i = 1:numel(MAP)
        p = MAP(i);
        VE = interp2(veRPM, veMAP, d.vol_eff, N, min(p, 1e5));
        m_air = VE*p/(eng.R_air*eng.T_int)*Vc;
        if m_air > thAir(end)
            continue
        end
        m_fuel = m_air/eng.AFR;
        eta = eta_scale*interp2(thRPM, thAir, d.Thermo_eff, N, m_air);
        mdot = eng.num_cyl*(m_air + m_fuel)*N/120;
        p_exh = 97708 + 7.06e4*mdot - 3.826e4*mdot^2;
        if p > 1e5
            p_exh = max(p_exh, eng.p3_p2*p);
        end
        BMEP = eta*m_fuel*eng.LHV/Vc/1e5 + (p - p_exh)/1e5 - FMEP;
        T(i,j)  = BMEP*1e5*Vd/(4*pi);
        mf(i,j) = eng.num_cyl*m_fuel*N/120;
    end
end

% full load torque: BMW curve, limited by the map
w = rpm*2*pi/60;
T_bmw = interp1([eng.T_lowend.rpm 4000 eng.rpm_redline], [eng.T_lowend.T eng.T_rated eng.T_rated], rpm);
P_bmw = inf(size(rpm));
hi = rpm > 4000;
P_bmw(hi) = interp1([4000 5000 eng.rpm_redline], [eng.T_rated*4000*2*pi/60 eng.P_rated eng.P_rated], rpm(hi));
T_max = min([T_bmw; P_bmw./w; max(T, [], 1, 'omitnan')]);

% fuel rate on a torque grid
Tq = 0:2:300;
fuel = zeros(numel(rpm), numel(Tq));
for j = 1:numel(rpm)
    [~, ipk] = max(T(:,j));
    Tc = [];  Fc = [];
    for i = 2:ipk
        if ~isnan(T(i,j)) && (isempty(Tc) || T(i,j) > Tc(end))
            Tc(end+1) = T(i,j);
            Fc(end+1) = mf(i,j);
        end
    end
    fuel(j,:) = interp1(Tc, Fc, min(Tq, T_max(j)), 'linear', 'extrap');
end
fuel = max(fuel, 0);
bsfc = fuel./(w'*Tq)*3.6e9;    % g/kWh
bsfc(:,1) = NaN;
bsfc(Tq > T_max') = NaN;

eng.Tmax.rpm = rpm;   eng.Tmax.T = T_max;
eng.Tmin.rpm = rpm;   eng.Tmin.T = T(1,:);
eng.fuel.rpm = rpm;   eng.fuel.T = Tq;   eng.fuel.rate = fuel;
eng.bsfc = bsfc;

%% battery: course cell maps scaled to the pack (110 in series, parallel count from 58 Ah)
c5 = load(batt.datafile);
c5 = c5.batt;
Np = batt.C_rated/interp2(c5.cap_max.curr, c5.cap_max.temp, c5.cap_max.cap_max, 7, 25);
batt.cap.temp = c5.cap_max.temp;
batt.cap.curr = c5.cap_max.curr*Np;
batt.cap.Q    = c5.cap_max.cap_max*Np;
batt.voc.temp = c5.voc.temp;
batt.voc.soc  = c5.voc.soc;
batt.voc.V    = batt.Ns*c5.voc.voc;
% 0.15 ohm at 25 C with the cell's temperature trend, flat in SOC
r_dis = interp1(c5.r_int_dis.soc, c5.r_int_dis.r_int', 0.5);
r_chg = interp1(c5.r_int_chg.soc, c5.r_int_chg.r_int', 0.5);
r_ref = interp1(c5.r_int_dis.temp, r_dis, 25);
batt.rdis.temp = c5.r_int_dis.temp;
batt.rdis.soc  = c5.r_int_dis.soc;
batt.rdis.R    = batt.R_ref*r_dis(:)/r_ref*ones(1, numel(batt.rdis.soc));
batt.rchg.temp = c5.r_int_chg.temp;
batt.rchg.soc  = c5.r_int_chg.soc;
batt.rchg.R    = batt.R_ref*r_chg(:)/r_ref*ones(1, numel(batt.rchg.soc));

%% motor limits and loss map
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

%% drive cycle (course FTP .mat file, or an EPA text file: time [s], speed [mph])
if endsWith(cyc.file, '.mat')
    d = load(cyc.file);
    cyc.t = d.time_in_s(:);
    cyc.v = d.velocity_in_mph(:)*0.44704;
else
    d = readmatrix(cyc.file);
    d = d(all(~isnan(d), 2), :);
    cyc.t = d(:,1);
    cyc.v = d(:,2)*0.44704;
end
cyc.t_end = cyc.t(end);
spd_profile = [cyc.t, cyc.v];

%% controller settings (used in hev_supervisor.m)
ctrl.Ts     = 0.01;
ctrl.eta_dl = trans.efficiency*fd.efficiency;
ctrl.r      = whl.radius;
ctrl.tau_P  = 5;             % s, power averaging

ctrl.soc_max     = 0.98;     % no regen above
ctrl.soc_chg_max = 0.95;     % no engine charging above
ctrl.soc_cs      = 0.20;     % charge sustaining below
ctrl.soc_cs_end  = 0.24;     % CS charging stops at
ctrl.soc_min     = 0.15;     % engine forced on below
ctrl.soc_min_off = 0.17;
ctrl.P_on        = 15e3;     % W
ctrl.P_off       = 8e3;
ctrl.P_on_cs     = 10e3;
ctrl.P_off_cs    = 5e3;
ctrl.v_on        = 70/3.6;   % m/s
ctrl.v_off       = 60/3.6;
ctrl.v_stop      = 0.5;
ctrl.k_mot       = 0.90;
ctrl.rpm_K0      = 1200;
ctrl.T_chg       = 100;      % Nm
ctrl.T_chg_min   = 10;
ctrl.P_rgn_min   = 2000;     % W
ctrl.Te_frac     = 0.90;
ctrl.k_store     = 0.80;
ctrl.CS_init     = 0;

% engine best efficiency line: middle of the band within 2% of the best BSFC at each speed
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

% gear map: least battery power for EV points, least fuel per kWh for engine points
ctrl.shift.v      = 0:0.5:65;
ctrl.shift.pedal  = 0:0.05:1;
ctrl.shift.t_hold = 1.0;
G = ones(numel(ctrl.shift.pedal), numel(ctrl.shift.v));
for i = 1:numel(ctrl.shift.pedal)
    pedal = ctrl.shift.pedal(i);
    for j = 1:numel(ctrl.shift.v)
        v = ctrl.shift.v(j);
        P_wheel = pedal*whl.F_acc_max*v;
        P = P_wheel/ctrl.eta_dl;
        use_engine = P_wheel > ctrl.P_on || v > ctrl.v_on;
        cost = inf(1, 8);
        P_avail = zeros(1, 8);
        for g = 1:8
            w = v/whl.radius*fd.ratio*trans.ratio(g);
            rpm = w*60/(2*pi);
            if rpm < 1250 || rpm > 6500
                continue
            end
            Te_max = interp1(ctrl.rpm, ctrl.Te_max, rpm);
            Tm_max = interp1(ctrl.rpm, ctrl.Tm_max, rpm);
            P_avail(g) = (Te_max + Tm_max)*w;
            T = P/w;
            if pedal == 0
                cost(g) = -g;
            elseif ~use_engine && T <= Tm_max
                cost(g) = P + interp2(mot.loss.T, mot.loss.rpm, mot.loss.P, T, rpm);
            elseif use_engine && T <= ctrl.Te_frac*Te_max
                T_chg = min(ctrl.T_chg, -interp1(ctrl.rpm, ctrl.Tm_gen, rpm));
                Te = max(T, min(interp1(ctrl.rpm, ctrl.Te_opt, rpm), T + T_chg));
                fr = interp2(eng.fuel.T, eng.fuel.rpm, eng.fuel.rate, Te, rpm);
                cost(g) = fr/(P + ctrl.k_store*(Te - T)*w);
            end
        end
        if any(P_avail > 0)
            [c, g] = min(cost);
            if isinf(c)
                [~, g] = max(P_avail);
            end
            G(i,j) = g;
        end
    end
end

% upshift map: pedal +0.05, speed -2 m/s. downshift map: pedal -0.05, speed +2 m/s
[nP, nV] = size(G);
for i = 1:nP
    for j = 1:nV
        ctrl.shift.up(i,j) = G(min(i+1, nP), max(j-4, 1));
        ctrl.shift.dn(i,j) = G(max(i-1, 1), min(j+4, nV));
    end
end

clearvars -except veh whl eng k0 batt mot trans fd drv cyc ctrl spd_profile
