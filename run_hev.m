% BMW 330e hybrid - full throttle test and range test.
% Range test: FTP-75 repeated from SOC 95% and a full 40 L tank until the tank is empty.
% The run is split where the battery reaches 20% SOC:
%   Engine + Motor             = SOC 95% -> 20%, the energy comes from the battery and the fuel
%   Engine (Battery below 20%) = battery held at about 20-24%, all the energy comes from the fuel
%   Full range                 = both, until the fuel is empty

init_all;
mdl = 'HEV_330e';
soc_start = 0.95;
tank_L = 40;
stop_at_20 = false;      % true = stop when the battery reaches 20% (Engine + Motor mode only)

%% full throttle
batt.soc_init = soc_start;
spd_profile = [0 250/3.6; 100 250/3.6];
W = get_signals(sim(mdl, 'StopTime', '20'));
spd_profile = [cyc.t, cyc.v];
vw = W.veh_v*3.6;
t_60mph  = W.t(find(vw >= 96.56, 1));
t_100    = W.t(find(vw >= 100, 1));
t_80_120 = W.t(find(vw >= 120, 1)) - W.t(find(vw >= 80, 1));
Pw = piece_stats(W, 1:numel(W.t), whl);

%% range test
soc = soc_start;
fuel_left = tank_L*eng.rho_fuel;      % kg
dist = 0;
n = 0;
Rd = [];  Rs = [];                    % results of each piece of a cycle: Engine + Motor part, Engine part
trace = [0, soc*100];                 % km, SOC % (every 10 s)
cycles = [];
S2 = [];
while fuel_left > 0 && n < 80
    n = n + 1;
    batt.soc_init = soc;
    S = get_signals(sim(mdl));

    j = numel(S.t);
    if S.eng_fuel_kg(end) >= fuel_left
        j = find(S.eng_fuel_kg >= fuel_left, 1);       % tank empty
    end
    jcs = find(S.ctrl_CS == 1, 1);                     % battery at 20%
    if ctrl.CS_init == 1
        jcs = 1;                                       % whole cycle is below 20%
    elseif isempty(jcs) || jcs > j
        jcs = j + 1;
    end
    if jcs > 1
        Rd = [Rd; piece_stats(S, 1:jcs-1, whl)];
    end
    if jcs <= j
        Rs = [Rs; piece_stats(S, jcs:j, whl)];
    end

    i = [1:1000:j, j];
    trace = [trace; dist + S.veh_dist(i)/1e3, S.batt_soc(i)*100];
    cycles(n,:) = [n, soc*100, S.batt_soc(j)*100, S.eng_fuel_kg(j)/eng.rho_fuel, dist + S.veh_dist(j)/1e3, jcs <= j];
    fprintf('cycle %2d: SOC %4.1f -> %4.1f %%, fuel %.3f L, total %5.1f km\n', cycles(n,1:5));

    if n == 1
        S1 = structfun(@(x) x(1:10:end), S, 'UniformOutput', false);    % an Engine + Motor cycle (every 0.1 s)
    end
    if jcs == 1 && j == numel(S.t)
        S2 = structfun(@(x) x(1:10:end), S, 'UniformOutput', false);    % an Engine (Battery below 20%) cycle
    end
    dist = dist + S.veh_dist(j)/1e3;
    fuel_left = fuel_left - S.eng_fuel_kg(j);
    soc = S.batt_soc(j);
    ctrl.CS_init = double(jcs <= j);
    if stop_at_20 && ctrl.CS_init == 1
        break                                          % battery at 20%: stop here
    end
end
ctrl.CS_init = 0;  batt.soc_init = soc_start;
if isempty(S2)
    S2 = S1;
end

%% results
Md = phase_summary(Rd, eng, cyc.t_end);
Ms = phase_summary(Rs, eng, cyc.t_end);
Mf = phase_summary([Rd; Rs], eng, cyc.t_end);
range_km = dist;
tab = {
 'Distance [km]',                       Md.dist,     Ms.dist,     Mf.dist
 'Fuel used [L]',                       Md.fuel_L,   Ms.fuel_L,   Mf.fuel_L
 'Fuel [L/100 km]',                     Md.L100,     Ms.L100,     Mf.L100
 'Battery energy used [kWh]',           Md.E_batt,   Ms.E_batt,   Mf.E_batt
 'Battery energy [kWh/100 km]',         Md.kWh100,   Ms.kWh100,   Mf.kWh100
 'CO2 [g/km]',                          Md.CO2,      Ms.CO2,      Mf.CO2
 'MPGe',                                Md.MPGe,     Ms.MPGe,     Mf.MPGe
 'Engine on time [%]',                  Md.eng_on,   Ms.eng_on,   Mf.eng_on
 'Engine starts per cycle',             Md.starts,   Ms.starts,   Mf.starts
 'Engine efficiency [%]',               Md.eta_eng,  Ms.eta_eng,  Mf.eta_eng
 'Motor efficiency, driving [%]',       Md.eta_mot,  Ms.eta_mot,  Mf.eta_mot
 'Motor efficiency, generating [%]',    Md.eta_gen,  Ms.eta_gen,  Mf.eta_gen
 'Regen energy per cycle [kWh]',        Md.regen,    Ms.regen,    Mf.regen
 'Braking energy recovered [%]',        Md.regen_pct, Ms.regen_pct, Mf.regen_pct
 'Engine charging per cycle [kWh]',      Md.chg,      Ms.chg,      Mf.chg
 'Peak engine power [kW]',              Md.P_eng,    Ms.P_eng,    Mf.P_eng
 'Peak motor power [kW]',               Md.P_mot,    Ms.P_mot,    Mf.P_mot
 'Peak combined power [kW]',            Md.P_comb,   Ms.P_comb,   Mf.P_comb
 'Peak wheel power [kW]',               Md.P_wheel,  Ms.P_wheel,  Mf.P_wheel
 'Time: stopped / coasting [%]',        Md.mode(1),  Ms.mode(1),  Mf.mode(1)
 'Time: EV (motor only) [%]',           Md.mode(2),  Ms.mode(2),  Mf.mode(2)
 'Time: engine only [%]',               Md.mode(3),  Ms.mode(3),  Mf.mode(3)
 'Time: engine + charging [%]',         Md.mode(4),  Ms.mode(4),  Mf.mode(4)
 'Time: boost (engine + motor) [%]',    Md.mode(5),  Ms.mode(5),  Mf.mode(5)
 'Time: braking [%]',                   Md.mode(6),  Ms.mode(6),  Mf.mode(6)
};
summary = {
 'Total range [km]',                    range_km
 'Engine + Motor range [km]',           Md.dist
 '0-60 mph [s]',                        t_60mph
 '0-100 km/h [s]',                      t_100
 '80-120 km/h [s]',                     t_80_120
 'Peak combined power, full throttle [kW]', Pw.P_comb
};
fprintf('\n%-40s %16s %28s %12s\n', '', 'Engine + Motor', 'Engine (Battery below 20%)', 'Full range');
for k = 1:size(tab, 1)
    fprintf('%-40s %16.2f %28.2f %12.2f\n', tab{k,:});
end
fprintf('\n');
for k = 1:size(summary, 1)
    fprintf('%-40s %10.2f\n', summary{k,:});
end

if ~exist('results', 'dir'), mkdir('results'); end
writecell([{'Parameter', 'Engine + Motor', 'Engine (Battery below 20%)', 'Full range'}; tab; summary, cell(size(summary, 1), 2)], 'results/hev_330e_results.csv');
writetable(array2table(cycles, 'VariableNames', {'cycle', 'SOC_start', 'SOC_end', 'fuel_L', 'km', 'battery_below_20'}), 'results/hev_330e_cycles.csv');
save('hev_results.mat', 'Md', 'Ms', 'Mf', 'Pw', 'W', 'S1', 'S2', 'trace', 'cycles', 'range_km', 'soc_start', 'tank_L');

hev_plots;


function S = get_signals(out)
% logged signals of one run
names = {'veh_v', 'cyc_v_ref', 'veh_F', 'veh_dist', 'batt_soc', 'batt_V', 'batt_I', 'batt_P', ...
         'mot_T', 'mot_rpm', 'mot_Pelec', 'eng_T', 'eng_rpm', 'eng_P', 'eng_fuel_kg', ...
         'k0_state', 'trans_gear', 'ctrl_mode', 'ctrl_eng_on', 'ctrl_T_brk', 'ctrl_CS'};
ts = out.get('veh_v');
S.t = ts.Time;
for k = 1:numel(names)
    ts = out.get(names{k});
    S.(names{k}) = squeeze(ts.Data);
end
end

function p = piece_stats(S, k, whl)
% totals over the samples k of one run (energies in kWh)
dt = S.t(2) - S.t(1);
t = S.t(k);
v = S.veh_v(k);
mode = S.ctrl_mode(k);
Pm = S.mot_T(k).*S.mot_rpm(k)*2*pi/60;          % motor shaft power
Pc = S.eng_P(k).*S.k0_state(k) + Pm;            % combined power into the gearbox
drive = S.mot_T(k) > 0.5;
gen = S.mot_T(k) < -0.5;
p.time    = numel(k)*dt;
p.dist    = (S.veh_dist(k(end)) - S.veh_dist(k(1)))/1e3;
p.fuel    = S.eng_fuel_kg(k(end)) - S.eng_fuel_kg(k(1));
p.E_batt  = trapz(t, S.batt_P(k))/3.6e6;
p.E_eng   = trapz(t, max(S.eng_P(k), 0))/3.6e6;
p.E_md    = trapz(t, Pm.*drive)/3.6e6;
p.E_me    = trapz(t, S.mot_Pelec(k).*drive)/3.6e6;
p.E_gm    = trapz(t, Pm.*gen)/3.6e6;
p.E_ge    = trapz(t, S.mot_Pelec(k).*gen)/3.6e6;
p.E_regen = trapz(t, max(-Pm, 0).*(mode == 5))/3.6e6;
p.E_chg   = trapz(t, max(-Pm, 0).*(mode == 3))/3.6e6;
p.E_fric  = trapz(t, S.ctrl_T_brk(k).*v/whl.radius)/3.6e6;
p.starts  = sum(diff(S.ctrl_eng_on(k)) > 0.5);
p.t_eng   = sum(S.ctrl_eng_on(k))*dt;
p.t_mode  = histcounts(mode, -0.5:1:5.5)*dt;
p.P_eng   = max(S.eng_P(k))/1e3;
p.P_mot   = max(Pm)/1e3;
p.P_comb  = max(Pc)/1e3;
p.P_wheel = max(S.veh_F(k).*v)/1e3;
ke = k(S.k0_state(k) == 1 & S.eng_T(k) > 0);  ke = ke(1:50:end);
km = k(abs(S.mot_T(k)) > 1);                  km = km(1:50:end);
ks = k(1:100:end);
p.eng_pts  = [S.eng_rpm(ke), S.eng_T(ke)];                                          % rpm, Nm
p.mot_pts  = [S.mot_rpm(km), S.mot_T(km)];                                          % rpm, Nm
p.comb_pts = [S.mot_rpm(ks), (S.eng_P(ks).*S.k0_state(ks) + S.mot_T(ks).*S.mot_rpm(ks)*2*pi/60)/1e3];   % rpm, kW
p.mode_pts = [S.veh_v(ks)*3.6, S.veh_F(ks).*S.veh_v(ks)/1e3, S.ctrl_mode(ks)];      % km/h, kW, mode
end

function M = phase_summary(R, eng, t_cyc)
% adds up the pieces of one phase
n_cyc = sum([R.time])/t_cyc;                    % number of drive cycles
M.dist    = sum([R.dist]);
M.fuel_L  = sum([R.fuel])/eng.rho_fuel;
M.E_batt  = sum([R.E_batt]);
M.L100    = 100*M.fuel_L/M.dist;
M.kWh100  = 100*M.E_batt/M.dist;
M.CO2     = M.fuel_L*2310/M.dist;
M.MPGe    = (M.dist/1.609344)/(M.fuel_L/3.78541 + max(M.E_batt, 0)/33.705);
M.eng_on  = 100*sum([R.t_eng])/sum([R.time]);
M.starts  = sum([R.starts])/n_cyc;
M.eta_eng = 100*sum([R.E_eng])/(sum([R.fuel])*eng.LHV/3.6e6);
M.eta_mot = 100*sum([R.E_md])/sum([R.E_me]);
M.eta_gen = 100*sum([R.E_ge])/sum([R.E_gm]);
M.regen   = sum([R.E_regen])/n_cyc;
M.chg     = sum([R.E_chg])/n_cyc;
M.regen_pct = 100*sum([R.E_regen])/(sum([R.E_regen]) + sum([R.E_fric]));
M.mode    = 100*sum(vertcat(R.t_mode), 1)/sum([R.time]);
M.P_eng   = max([R.P_eng]);
M.P_mot   = max([R.P_mot]);
M.P_comb  = max([R.P_comb]);
M.P_wheel = max([R.P_wheel]);
M.eng_pts  = vertcat(R.eng_pts);
M.mot_pts  = vertcat(R.mot_pts);
M.comb_pts = vertcat(R.comb_pts);
M.mode_pts = vertcat(R.mode_pts);
end
