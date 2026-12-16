function eng = engine_map(eng)
% fuel rate, BSFC and torque limits from a manifold pressure sweep at each speed

d = load(eng.datafile);
veRPM = double(d.vol_eff_RPM(1,:));
veMAP = double(d.vol_eff_MAP_in_Pa(:,1));
thRPM = double(d.Thermo_eff_RPM(1,:));
thAir = d.Thermo_eff_cyl_air_in_kg(:,1);
Vc = pi/4*eng.bore^2*eng.stroke;
Vd = eng.num_cyl*Vc;
eta_scale = (1 - eng.CR^(1-eng.gamma))/(1 - eng.CR_ref^(1-eng.gamma));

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
        eta    = eta_scale*interp2(thRPM, thAir, d.Thermo_eff, N, m_air);
        mdot   = eng.num_cyl*(m_air + m_fuel)*N/120;
        p_exh  = 97708 + 7.06e4*mdot - 3.826e4*mdot^2;
        if p > 1e5                              % boosted
            p_exh = max(p_exh, eng.p3_p2*p);
        end
        BMEP = eta*m_fuel*eng.LHV/Vc/1e5 + (p - p_exh)/1e5 - FMEP;
        T(i,j)  = BMEP*1e5*Vd/(4*pi);
        mf(i,j) = eng.num_cyl*m_fuel*N/120;
    end
end

% full load curve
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
    Tc = [];
    Fc = [];
    for i = 2:ipk
        if ~isnan(T(i,j)) && (isempty(Tc) || T(i,j) > Tc(end))
            Tc(end+1) = T(i,j);
            Fc(end+1) = mf(i,j);
        end
    end
    fuel(j,:) = interp1(Tc, Fc, min(Tq, T_max(j)), 'linear', 'extrap');
end
fuel = max(fuel, 0);
bsfc = fuel./(w'*Tq)*3.6e9;                     % g/kWh
bsfc(:,1) = NaN;
bsfc(Tq > T_max') = NaN;

eng.Tmax.rpm = rpm;   eng.Tmax.T = T_max;
eng.Tmin.rpm = rpm;   eng.Tmin.T = T(1,:);
eng.fuel.rpm = rpm;   eng.fuel.T = Tq;   eng.fuel.rate = fuel;
eng.bsfc = bsfc;
end
