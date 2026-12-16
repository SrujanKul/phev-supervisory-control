function [mode, eng_on, K0_cmd, T_eng, T_mot, T_brk, CS] = hev_supervisor(T_drv, F_brk, i_tot, P_avg, w_in, SOC, v, K0_prev, eng_prev, CS_prev, ctrl)
% called by HEV_330e.slx every ctrl.Ts (10 ms). Thresholds (ctrl.*) are set in init_all.m
% modes: 0 nothing, 1 EV, 2 engine, 3 engine + charging, 4 boost, 5 braking
% T_drv, w_in: driver torque request [Nm] and speed [rad/s] at the gearbox input; P_avg: 5 s average [W]
% F_brk: brake force request at the wheels [N]; *_prev: own outputs from the last step (for latching)

mode = 0;  T_eng = 0;  T_mot = 0;  T_brk = 0;

rpm = min(max(w_in*60/(2*pi), 0), 7000);
Tm_max = interp1(ctrl.rpm, ctrl.Tm_max, rpm);
Tm_gen = interp1(ctrl.rpm, ctrl.Tm_gen, rpm);
Te_max = interp1(ctrl.rpm, ctrl.Te_max, rpm);
Te_opt = interp1(ctrl.rpm, ctrl.Te_opt, rpm);

% charge sustaining (latched)
if CS_prev == 1 || SOC < ctrl.soc_cs || ctrl.CS_init == 1
    CS = 1;  P_on = ctrl.P_on_cs;  P_off = ctrl.P_off_cs;
else
    CS = 0;  P_on = ctrl.P_on;     P_off = ctrl.P_off;
end

% engine on/off, with separate on and off limits so it does not chatter
start_eng = P_avg > P_on || v > ctrl.v_on || T_drv > ctrl.k_mot*Tm_max || SOC < ctrl.soc_min;
stop_eng  = P_avg < P_off && v <= ctrl.v_off && T_drv <= ctrl.k_mot*Tm_max && SOC >= ctrl.soc_min_off;
if v < ctrl.v_stop && T_drv <= 0
    eng_on = 0;
elseif eng_prev == 0
    eng_on = double(start_eng);
else
    eng_on = double(~stop_eng);
end

K0_cmd = double(eng_on == 1 && F_brk <= 0 && rpm >= ctrl.rpm_K0);
mot_ok = SOC >= ctrl.soc_min || rpm < ctrl.rpm_K0;

if F_brk > 0
    mode = 5;
    F_rgn = 0;
    if SOC < ctrl.soc_max
        F_rgn = min(F_brk, -Tm_gen*i_tot/(ctrl.eta_dl*ctrl.r));
    end
    if F_rgn*v < ctrl.P_rgn_min
        F_rgn = 0;
    end
    T_mot = -F_rgn*ctrl.r*ctrl.eta_dl/i_tot;
    T_brk = (F_brk - F_rgn)*ctrl.r;

elseif T_drv <= 0
    mode = 0;

elseif K0_cmd == 0 || K0_prev == 0
    mode = 1;
    if mot_ok
        T_mot = T_drv;
    end

else
    % how much the motor may charge: fades to zero between 20% and 24% SOC when charge sustaining
    if CS == 1
        k = min(max((ctrl.soc_cs_end - SOC)/(ctrl.soc_cs_end - ctrl.soc_cs), 0), 1);
    elseif SOC < ctrl.soc_chg_max
        k = 1;
    else
        k = 0;
    end
    T_chg = k*min(ctrl.T_chg, -Tm_gen);
    if min(Te_opt - T_drv, T_chg) < ctrl.T_chg_min
        T_chg = 0;
    end

    if T_drv < Te_opt
        T_eng = min(Te_opt, T_drv + T_chg);
        T_mot = T_drv - T_eng;
        mode = 2;
        if T_mot < -0.5
            mode = 3;
        end
    elseif T_drv <= ctrl.Te_frac*Te_max
        mode = 2;
        T_eng = T_drv;
    else
        mode = 4;
        T_eng = Te_max;
        if mot_ok
            T_mot = T_drv - Te_max;
        end
    end
end
end
