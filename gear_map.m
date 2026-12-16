function G = gear_map(ctrl, eng, mot, whl, fd, trans)
% best gear over pedal and speed
% EV: least battery power, engine on: least fuel per kWh

nP = numel(ctrl.shift.pedal);
nV = numel(ctrl.shift.v);
G = ones(nP, nV);
for i = 1:nP
    for j = 1:nV
        v = ctrl.shift.v(j);
        P_wheel = ctrl.shift.pedal(i)*whl.F_acc_max*v;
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
            if ctrl.shift.pedal(i) == 0
                cost(g) = -g;                   % coasting, highest gear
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
                [~, g] = max(P_avail);          % not enough torque in any gear
            end
            G(i,j) = g;
        end
    end
end
end
