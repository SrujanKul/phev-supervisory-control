% plots from run_hev (loads hev_results.mat if run on its own)

if ~exist('Md', 'var')
    init_all;
    load('hev_results.mat');
end
nameD = 'Engine + Motor';
nameS = 'Engine (Battery below 20%)';
modes = {'stopped / coasting', 'EV (motor only)', 'engine only', 'engine + charging', 'boost (engine + motor)', 'braking'};
mc = [0.6 0.6 0.6; 0 0.45 0.74; 0.85 0.33 0.1; 0.47 0.67 0.19; 0.8 0.1 0.1; 0.49 0.18 0.56];
km_d = Md.dist;

%% 1 - range test: battery and fuel over distance
km_c = [0; cycles(:,5)];                                    % km at the end of each cycle
fuel_left = max(tank_L - [0; cumsum(cycles(:,4))], 0);      % L in the tank
f = figure('Color', 'w', 'Position', [50 50 1000 650]);
subplot(2,1,1)
patch([0 km_d km_d 0], [0 0 100 100], [0.85 0.92 1], 'EdgeColor', 'none'); hold on
patch([km_d range_km range_km km_d], [0 0 100 100], [1 0.9 0.82], 'EdgeColor', 'none');
plot(trace(:,1), trace(:,2), 'k', 'LineWidth', 1.5)
text(km_d/2, 92, sprintf('%s: %.0f km', nameD, Md.dist), 'HorizontalAlignment', 'center')
text((km_d + range_km)/2, 92, sprintf('%s: %.0f km', nameS, Ms.dist), 'HorizontalAlignment', 'center')
xlim([0 range_km]); ylim([0 100])
ylabel('SOC [%]'); grid on
title(sprintf('Range test: FTP-75 repeated from %.0f%% SOC and %.0f L of fuel, total %.0f km', soc_start*100, tank_L, range_km))
subplot(2,1,2)
patch([0 km_d km_d 0], [0 0 tank_L tank_L], [0.85 0.92 1], 'EdgeColor', 'none'); hold on
patch([km_d range_km range_km km_d], [0 0 tank_L tank_L], [1 0.9 0.82], 'EdgeColor', 'none');
plot(km_c, fuel_left, 'k', 'LineWidth', 1.5)
text(km_d/2, 0.2*tank_L, sprintf('%.1f L fuel + %.1f kWh battery\n%.2f L/100 km', Md.fuel_L, Md.E_batt, Md.L100), 'HorizontalAlignment', 'center')
text((km_d + range_km)/2, 0.75*tank_L, sprintf('%.1f L fuel\n%.2f L/100 km', Ms.fuel_L, Ms.L100), 'HorizontalAlignment', 'center')
xlim([0 range_km]); ylim([0 tank_L])
xlabel('Distance [km]'); ylabel('Fuel in tank [L]'); grid on
save_fig(f, 'fig1_range');

%% 2 - one FTP-75 in each mode
f = figure('Color', 'w', 'Position', [70 70 900 650]);
subplot(3,1,1)
plot(S1.t, S1.cyc_v_ref*3.6, 'k', S1.t, S1.veh_v*3.6, 'r--')
ylabel('Speed [km/h]'); legend('target', 'vehicle'); title('FTP-75'); grid on
subplot(3,1,2)
plot(S1.t, S1.eng_T, 'r', S1.t, S1.mot_T, 'b')
ylabel('Torque [Nm]'); legend('engine', 'motor'); title(nameD); grid on
subplot(3,1,3)
plot(S2.t, S2.eng_T, 'r', S2.t, S2.mot_T, 'b')
xlabel('Time [s]'); ylabel('Torque [Nm]'); legend('engine', 'motor'); title(nameS); grid on
save_fig(f, 'fig2_ftp_cycle');

%% 3-5 - engine and motor operating points, one figure per mode
maps = {Md, nameD, 'fig3_maps_engine_motor'; Ms, nameS, 'fig4_maps_engine_below_20'; Mf, 'Full range', 'fig5_maps_full_range'};
for k = 1:3
    M = maps{k,1};
    f = figure('Color', 'w', 'Position', [90 90 1400 550]);
    subplot(1,2,1); engine_map(M.eng_pts, eng, ctrl);
    subplot(1,2,2); motor_map(M.mot_pts, mot);
    sgtitle(maps{k,2})
    save_fig(f, maps{k,3});
end

%% 6 - where each supervisor mode is used
f = figure('Color', 'w', 'Position', [130 130 1400 550]);
P = {Md.mode_pts, Ms.mode_pts};
names = {nameD, nameS};
P_on = [ctrl.P_on ctrl.P_on_cs]/1e3;
for s = 1:2
    subplot(1,2,s); hold on
    for m = 0:5
        q = P{s}(P{s}(:,3) == m, :);
        if isempty(q), q = NaN(1, 3); end      % keep the legend in step when a mode never occurs (boost)
        plot(q(:,1), q(:,2), '.', 'Color', mc(m+1,:), 'MarkerSize', 8)
    end
    xline(ctrl.v_on*3.6, 'k--', '70 km/h');
    yline(P_on(s), 'k--', sprintf('%.0f kW (5 s average)', P_on(s)));
    xlabel('Vehicle speed [km/h]'); ylabel('Wheel power [kW]'); title(names{s}); grid on
    legend(modes, 'Location', 'northwest')      % xline / yline come after the modes, so they get no entry
end
save_fig(f, 'fig6_supervisor_modes');




function engine_map(pts, eng, ctrl)
lev = [255 260 265 270 280 290 300 320 350 400 500 600];
contourf(eng.fuel.rpm, eng.fuel.T, eng.bsfc', [250 lev], 'LineStyle', 'none'); hold on
[C, h] = contour(eng.fuel.rpm, eng.fuel.T, eng.bsfc', lev, 'LineColor', [0.3 0.3 0.3]);
clabel(C, h, 'FontSize', 8);
colormap(gca, parula); clim([250 400]); cb = colorbar; cb.Label.String = 'BSFC [g/kWh]';
p1 = plot(eng.Tmax.rpm, eng.Tmax.T, 'k', 'LineWidth', 2);
p2 = plot(ctrl.rpm, ctrl.Te_opt, 'm--', 'LineWidth', 2);
p3 = plot(pts(:,1), pts(:,2), 'r.', 'MarkerSize', 8);
xlim([800 4500]); ylim([0 320])
xlabel('Engine speed [rpm]'); ylabel('Engine torque [Nm]'); title('Engine BSFC [g/kWh]')
legend([p1 p2 p3], 'max torque', 'best efficiency line', 'operating points', 'Location', 'southeast')
end

function motor_map(pts, mot)
[Tg, Wg] = meshgrid(mot.loss.T, mot.loss.rpm*2*pi/60);
Pm = abs(Tg.*Wg);
eff = Pm./(Pm + mot.loss.P);
eff(Tg < 0) = (Pm(Tg < 0) - mot.loss.P(Tg < 0))./Pm(Tg < 0);
eff(Wg == 0 | abs(Tg) > interp1(mot.Tmax.rpm, mot.Tmax.T, mot.loss.rpm)') = NaN;
lev = [70 80 85 88 90 92 93 94 95];
contourf(mot.loss.rpm, mot.loss.T, eff'*100, [0 lev 96], 'LineStyle', 'none'); hold on
[C, h] = contour(mot.loss.rpm, mot.loss.T, eff'*100, lev, 'LineColor', [0.3 0.3 0.3]);
clabel(C, h, 'FontSize', 8);
colormap(gca, parula); clim([80 96]); cb = colorbar; cb.Label.String = 'Efficiency [%]';
p1 = plot(mot.Tmax.rpm, mot.Tmax.T, 'k', 'LineWidth', 2);
plot(mot.Tmax.rpm, -mot.Tmax.T, 'k', 'LineWidth', 2)
p2 = plot(mot.Tgen.rpm, mot.Tgen.T, 'm--', 'LineWidth', 2);
p3 = plot(pts(:,1), pts(:,2), 'r.', 'MarkerSize', 8);
xlim([0 5000]); ylim([-290 290])
xlabel('Motor speed [rpm]'); ylabel('Motor torque [Nm]'); title('Motor efficiency [%]')
legend([p1 p2 p3], 'max torque', 'regen limit', 'operating points', 'Location', 'northeast')
end

function save_fig(f, name)
if ~exist('results', 'dir'), mkdir('results'); end
exportgraphics(f, ['results/' name '.png'], 'Resolution', 200);
end
