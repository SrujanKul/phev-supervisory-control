% called at the end of run_hev.m

% SOC over the range test
f = figure('Color', 'w');
plot(trace(:,1), trace(:,2), 'k'); hold on
xline(Md.dist, 'k--');
xlabel('Distance [km]'); ylabel('SOC [%]'); grid on
ylim([0 100])
exportgraphics(f, 'results/soc_range_test.png', 'Resolution', 200);

% one cycle above and one below 20% SOC
figure('Color', 'w');
subplot(3,1,1)
plot(S1.t, S1.cyc_v_ref*3.6, 'k', S1.t, S1.veh_v*3.6, 'r--')
ylabel('Speed [km/h]'); legend('target', 'vehicle'); grid on
subplot(3,1,2)
plot(S1.t, S1.eng_T, 'r', S1.t, S1.mot_T, 'b')
ylabel('Torque [Nm]'); legend('engine', 'motor'); title('SOC above 20%'); grid on
subplot(3,1,3)
plot(S2.t, S2.eng_T, 'r', S2.t, S2.mot_T, 'b')
xlabel('Time [s]'); ylabel('Torque [Nm]'); title('charge sustaining'); grid on

% engine operating points on the BSFC map
figure('Color', 'w'); hold on
[C, h] = contour(eng.fuel.rpm, eng.fuel.T, eng.bsfc', [255 260 265 270 280 300 350 400 500]);
clabel(C, h);
plot(eng.Tmax.rpm, eng.Tmax.T, 'k', 'LineWidth', 2)
plot(ctrl.rpm, ctrl.Te_opt, 'm--', 'LineWidth', 2)
plot(Mf.eng_pts(:,1), Mf.eng_pts(:,2), 'r.')
xlim([800 4500]); ylim([0 320])
xlabel('Engine speed [rpm]'); ylabel('Engine torque [Nm]')
legend('BSFC [g/kWh]', 'max torque', 'best efficiency', 'operating points', 'Location', 'southeast')
