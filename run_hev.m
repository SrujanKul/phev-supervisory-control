% full throttle test, then FTP-75 repeated from 95% SOC until the 40 L tank is empty
init_all;
mdl = 'HEV_330e';
soc_start = 0.95;
tank_L    = 40;

%% full throttle
batt.soc_init = soc_start;
spd_profile = [0 250/3.6; 100 250/3.6];
W = get_signals(sim(mdl, 'StopTime', '20'));
spd_profile = [cyc.t, cyc.v];
v_kmh = W.veh_v*3.6;
t_60mph = W.t(find(v_kmh >= 96.56, 1));
t_100   = W.t(find(v_kmh >= 100, 1));

%% range test
soc = soc_start;
fuel_left = tank_L*eng.rho_fuel;
dist = 0;
n = 0;
Rd = [];            % SOC above 20%
Rs = [];            % charge sustaining
trace = [0, soc*100];
cycles = [];
S2 = [];
while fuel_left > 0 && n < 80
    n = n + 1;
    batt.soc_init = soc;
    S = get_signals(sim(mdl));

    % last sample with fuel in the tank
    j = numel(S.t);
    if S.eng_fuel_kg(end) >= fuel_left
        j = find(S.eng_fuel_kg >= fuel_left, 1);
    end

    % split the cycle where the battery reaches 20%
    jcs = find(S.ctrl_CS == 1, 1);
    if ctrl.CS_init == 1
        jcs = 1;
    elseif isempty(jcs) || jcs > j
        jcs = j + 1;
    end
    if jcs > 1
        Rd = [Rd; cycle_totals(S, 1:jcs-1)];
    end
    if jcs <= j
        Rs = [Rs; cycle_totals(S, jcs:j)];
    end

    i = [1:1000:j, j];
    trace = [trace; dist + S.veh_dist(i)/1e3, S.batt_soc(i)*100];
    cycles(n,:) = [n, soc*100, S.batt_soc(j)*100, S.eng_fuel_kg(j)/eng.rho_fuel, dist + S.veh_dist(j)/1e3, jcs <= j];
    fprintf('cycle %2d: SOC %4.1f -> %4.1f %%, fuel %.3f L, total %5.1f km\n', cycles(n,1:5));

    % keep one cycle of each mode for the plots
    if n == 1
        S1 = S;
    elseif jcs == 1 && j == numel(S.t)
        S2 = S;
    end

    dist = dist + S.veh_dist(j)/1e3;
    fuel_left = fuel_left - S.eng_fuel_kg(j);
    soc = S.batt_soc(j);
    ctrl.CS_init = double(jcs <= j);
end

%% results
Md = mode_summary(Rd, eng, cyc.t_end);
Ms = mode_summary(Rs, eng, cyc.t_end);
Mf = mode_summary([Rd; Rs], eng, cyc.t_end);

fprintf('\n0-60 mph %.2f s, 0-100 km/h %.2f s\n\n', t_60mph, t_100);
tab = {'Parameter', 'Engine + Motor', 'Engine (Battery below 20%)', 'Full range'};
names = fieldnames(Md);
label = {'Distance [km]', 'Fuel used [L]', 'Fuel [L/100 km]', 'Battery energy used [kWh]', ...
         'Battery energy [kWh/100 km]', 'Engine on time [%]', 'Engine starts per cycle', ...
         'Engine efficiency [%]', 'Motor efficiency, driving [%]', 'Time: EV (motor only) [%]', ...
         'Time: engine + charging [%]'};
for k = 1:numel(label)
    x = names{k};
    tab(end+1,:) = {label{k}, Md.(x), Ms.(x), Mf.(x)};
    fprintf('%-32s %10.2f %10.2f %10.2f\n', label{k}, Md.(x), Ms.(x), Mf.(x));
end
writecell(tab, 'results/hev_330e_results.csv');
writetable(array2table(cycles, 'VariableNames', {'cycle', 'SOC_start', 'SOC_end', 'fuel_L', 'km', 'battery_below_20'}), 'results/hev_330e_cycles.csv');

hev_plots;


function S = get_signals(out)
names = {'veh_v', 'cyc_v_ref', 'veh_dist', 'batt_soc', 'batt_P', 'mot_T', 'mot_rpm', 'mot_Pelec', ...
         'eng_T', 'eng_rpm', 'eng_P', 'eng_fuel_kg', 'k0_state', 'ctrl_mode', 'ctrl_eng_on', 'ctrl_CS'};
for k = 1:numel(names)
    ts = out.get(names{k});
    S.(names{k}) = squeeze(ts.Data);
end
ts = out.get('veh_v');
S.t = ts.Time;
end

function p = cycle_totals(S, k)
% energies in kWh
dt = S.t(2) - S.t(1);
t  = S.t(k);
Pm = S.mot_T(k).*S.mot_rpm(k)*2*pi/60;
drive = S.mot_T(k) > 0.5;
p.time   = numel(k)*dt;
p.dist   = (S.veh_dist(k(end)) - S.veh_dist(k(1)))/1e3;
p.fuel   = S.eng_fuel_kg(k(end)) - S.eng_fuel_kg(k(1));
p.E_batt = trapz(t, S.batt_P(k))/3.6e6;
p.E_eng  = trapz(t, max(S.eng_P(k), 0))/3.6e6;
p.E_mot  = trapz(t, Pm.*drive)/3.6e6;
p.E_elec = trapz(t, S.mot_Pelec(k).*drive)/3.6e6;
p.starts = sum(diff(S.ctrl_eng_on(k)) > 0.5);
p.t_eng  = sum(S.ctrl_eng_on(k))*dt;
p.t_ev   = sum(S.ctrl_mode(k) == 1)*dt;
p.t_chg  = sum(S.ctrl_mode(k) == 3)*dt;
ke = k(S.k0_state(k) == 1 & S.eng_T(k) > 0);
ke = ke(1:50:end);
p.eng_pts = [S.eng_rpm(ke), S.eng_T(ke)];
end

function M = mode_summary(R, eng, t_cyc)
% field order has to match the labels in the results table
time = sum([R.time]);
M.dist     = sum([R.dist]);
M.fuel_L   = sum([R.fuel])/eng.rho_fuel;
M.L100     = 100*M.fuel_L/M.dist;
M.E_batt   = sum([R.E_batt]);
M.kWh100   = 100*M.E_batt/M.dist;
M.eng_on   = 100*sum([R.t_eng])/time;
M.starts   = sum([R.starts])/(time/t_cyc);
M.eta_eng  = 100*sum([R.E_eng])/(sum([R.fuel])*eng.LHV/3.6e6);
M.eta_mot  = 100*sum([R.E_mot])/sum([R.E_elec]);
M.ev       = 100*sum([R.t_ev])/time;
M.charging = 100*sum([R.t_chg])/time;
M.eng_pts  = vertcat(R.eng_pts);
end
