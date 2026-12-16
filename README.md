# Supervisory control of a plug-in hybrid

## Problem

In a P2 parallel hybrid the engine and the electric motor sit on the same shaft, separated by a clutch. The driver
only requests a torque. A supervisory controller decides how it is produced: whether the engine runs, whether the clutch is
closed, and how the torque is divided between engine, motor and friction brakes. These decisions set the fuel consumption and
determine whether the battery charge can be maintained once it is depleted.

This project develops a forward-facing Simulink model of a BMW 330e-type powertrain and a rule-based supervisor for it.
The controller has to follow the FTP-75 cycle, use the battery while charge is available, and sustain it at about 20 % state
of charge (SOC) afterwards.

## Powertrain model

A PID driver model converts the speed error into a pedal signal. The supervisor turns this into
engine, motor and brake torque, and the vehicle speed follows from the longitudinal dynamics.

- Engine: the fuel map is computed by sweeping manifold pressure at each speed. Volumetric and thermal efficiency come from
  course engine data and are scaled to the B48 engine (2.0 L, 11:1, turbocharged).
- Motor: 80 kW and 265 Nm, with the loss model $P_{loss} = k_c T^2 + k_i \omega + k_w \omega^3 + C_0$.
- Battery: equivalent circuit with open-circuit voltage and resistance from cell data, scaled to 110 cells in series.
- Gearbox: eight speeds with a precomputed gear map.

## Supervisor

`hev_supervisor.m` runs every 10 ms and selects one of six modes: coasting, electric, engine, engine with charging, boost or
braking.

The engine starts when the 5 s average power demand exceeds 15 kW, above 70 km/h, or when the request approaches the motor torque
limit. It stops below 8 kW and 60 km/h. The separate thresholds and the averaged power prevent
frequent starts on short transients. In charge-sustaining operation the power thresholds drop to 10 and 5 kW.

With the engine running, the torque split follows the best-efficiency torque $T_{opt}(\omega)$ of the engine:

```math
T_{eng} = \min\left(T_{opt},\ T_{drv} + T_{chg}\right), \qquad T_{mot} = T_{drv} - T_{eng} \qquad \text{for } T_{drv} < T_{opt}
```

The motor absorbs the surplus as charging torque $T_{chg}$, which is limited to 100 Nm. In charge-sustaining operation it is reduced
linearly to zero between 20 and 24 % SOC, so the SOC settles in this band. Above $T_{opt}$ the engine supplies the full
request, and the motor assists only when the request exceeds 90 % of the engine's maximum torque.

During braking the motor takes up to 20 kW and the friction brakes supply the remainder.

The gear map is computed offline. For every pedal position and speed it selects the gear with the lowest battery power in
electric mode, or the lowest fuel consumption per unit of energy when the engine is on. Separate upshift and downshift maps and
a 1 s hold time avoid gear hunting.

## Implementation

| File | Purpose |
|---|---|
| `hev_supervisor.m` | Mode selection, engine start/stop, torque split |
| `HEV_330e.slx` | Driver, engine, clutch, motor, battery, gearbox and vehicle |
| `engine_parameters.m` | Vehicle and component parameters |
| `init_all.m` | Builds the battery, motor and controller data |
| `engine_map.m`, `gear_map.m` | Engine fuel map and gear selection map |
| `run_hev.m`, `hev_plots.m` | Full-throttle test, range test, tables and plots |

## Running the code

Requires MATLAB and Simulink (R2025b).

The engine and cell maps are course data and are not included. `init_all.m` expects two files in `data/`:

| File | Contents |
|---|---|
| `Fall2026_Part_3.mat` | `vol_eff` over `vol_eff_MAP_in_Pa` and `vol_eff_RPM`, `Thermo_eff` over `Thermo_eff_cyl_air_in_kg` and `Thermo_eff_RPM` |
| `HW05_data_2026.mat` | struct `batt` with `cap_max`, `voc`, `r_int_dis` and `r_int_chg` as functions of temperature and SOC or current |

```matlab
run_hev
```

## Results

The test repeats the FTP-75 from 95 % SOC with 40 L of fuel until the tank is empty.

| Simulation | Charge depleting | Charge sustaining |
|---|---|---|
| Distance | 475 km | 373 km |
| Fuel consumption | 4.05 L/100 km | 5.56 L/100 km |
| Battery energy | 3.4 kWh/100 km | −0.3 kWh/100 km |
| Engine on | 17 % of the time | 30 % of the time |
| Average engine efficiency | 30.6 % | 29.5 % |

<img src="results/soc_range_test.png" width="420" alt="Battery state of charge over the range test">

Acceleration from 0 to 100 km/h takes 6.1 s, compared with 5.9 s quoted by BMW. No measured cycle data was available for this vehicle,
so the fuel consumption is not validated. The model neglects fuel for engine starts, clutch slip and cold-start effects, which
makes the result optimistic.

## Credits

Part of a four-person project in Advanced and Electrified Powertrains, Clemson University, Fall 2026, with Rathin Jaikol,
Andrei Ambalov and Anoop Kumar. This repository contains my hybrid model and supervisor.
[Team report](https://srujankul.github.io/assets/docs/phev-supervisory-control-report.pdf).
