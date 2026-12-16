# Supervisory control of a P2 plug-in hybrid

A plug-in hybrid has to decide, many times a second, whether the engine runs, whether its clutch is closed, and how the
torque splits between engine, motor and brakes. Get it wrong and the engine idles at poor efficiency or the battery
drains. I built a forward-facing Simulink model of a BMW 330e-type powertrain and the rule-based supervisor that makes
those decisions every 10 ms.

**Result, in simulation: once the battery reaches 20 %, the supervisor holds it there.** Over repeated FTP-75 cycles the
battery returns to the same 22.7 % SOC at the end of each one, at 5.5 L/100 km (42 mpg). Speed stays within 1.5 mph of the trace.

![SOC and fuel over 48 repeated FTP-75 cycles until the tank is empty](results/fig1_range.png)

The test starts at 95 % SOC with 40 L of fuel and repeats the FTP-75 until the tank is empty. The slope change at 475 km
is the supervisor switching from using up the battery to sustaining it. Total range is 848 km.

## What the supervisor does

![Speed, engine torque and motor torque over one FTP-75](results/fig2_ftp_cycle.png)

The motor drives alone at low power. The engine starts when the 5 s average power demand passes 15 kW (10 kW below 20 %
SOC), above 70 km/h, or when the motor runs out of torque. Once on, it runs towards its best-efficiency torque and the motor
absorbs the surplus. Braking goes to the motor first, up to 20 kW, and the friction brakes take the rest.

Decisions that mattered:

- **Separate on and off limits for the engine** (15/8 kW, 70/60 km/h). With a single threshold it would switch on and off at every ripple.
- **The power average, not the instantaneous demand, starts the engine.** Short bursts stay electric.
- **Charging fades out between 20 % and 24 % SOC.** That is what makes the battery settle instead of cycling between limits.
  The cost shows in the engine map below: with less charging torque available, the engine sits under its best line more often.
- **The gear map is computed offline**: least battery power in electric mode, least fuel per kWh with the engine on, with
  offset up and down maps and a 1 s hold.

![Engine and motor operating points on their efficiency maps](results/fig5_maps_full_range.png)

Engine points follow the dashed best-efficiency line when there is room to charge and fall below it when there is not.
Average engine efficiency is 30 %, against 32 % at the best point of its map.

| FTP-75, simulated | Above 20 % SOC | Below 20 % SOC |
|---|---|---|
| Distance | 475 km | 373 km |
| Fuel | 4.05 L/100 km | 5.56 L/100 km |
| Battery energy | 3.4 kWh/100 km | about zero |
| Electric driving, share of time | 41 % | 31 % |
| Engine starts per cycle | 10 | 25 |

Full tables: [`results/hev_330e_results.csv`](results/hev_330e_results.csv) and
[`results/hev_330e_cycles.csv`](results/hev_330e_cycles.csv), both written by `run_hev.m`.

## How much to trust it

There was no test data for this car and cycle, so this is a plausibility check, not a validation.

- 0–100 km/h takes 6.1 s in the model; BMW quotes 5.9 s.
- 42 mpg is a raw cycle result. Scaled by 0.7 as a rough allowance for label conditions, it is about 30 mpg; the EPA label is 27 mpg.
- The engine map comes from course engine data scaled to the B48's stroke, compression ratio and boost. It is not BMW data.
- Engine starts cost no fuel, the clutch locks instantly and the engine is always warm. With 25 starts per cycle that flatters the fuel figure.
- Above 20 % SOC the engine also charges the battery, which wastes fuel in a car that can be plugged in. Switching that off is the first
  thing I would change, followed by a comparison with dynamic programming.

## Run it

Needs MATLAB and Simulink (saved in R2025b), no other toolboxes.

**Two input files are missing from this repo.** The engine and cell maps are course material that I can't share. Put your own in `data/`:

| File | Variables |
|---|---|
| `Fall2026_Part_3.mat` | `vol_eff` over `vol_eff_MAP_in_Pa` × `vol_eff_RPM`; `Thermo_eff` over `Thermo_eff_cyl_air_in_kg` × `Thermo_eff_RPM` |
| `HW05_data_2026.mat` | struct `batt` with `cap_max` (`temp`, `curr`, `cap_max`), `voc` (`temp`, `soc`, `voc`), `r_int_dis` and `r_int_chg` (`temp`, `soc`, `r_int`) |

Then, from the repo folder:

```matlab
run_hev
```

It runs a full-throttle test, then about 48 drive cycles, writes the CSV files and figures to `results/` and prints the
tables. Cycle 1 should go from 95.0 % to 91.9 % SOC on 0.680 L. For a shorter run set `stop_at_20 = true`.

| File | What it is |
|---|---|
| `hev_supervisor.m` | The supervisor: engine on/off, clutch, torque split. Start here |
| `HEV_330e.slx` | Driver, controller, engine, K0 clutch, motor, battery, gearbox and vehicle |
| `init_all.m` | Builds the engine, motor and battery maps, the best-efficiency line and the gear map |
| `engine_parameters.m` | All vehicle and component parameters |
| `run_hev.m`, `hev_plots.m` | Test runs, result tables and figures |

## Credits

My part of a four-person project for Advanced and Electrified Powertrains at Clemson University, Fall 2026, with Rathin Jaikol, Andrei Ambalov
and Anoop Kumar. The team compared this car with a BMW i4; the i4 model is a teammate's and is not here. The
[team report](https://srujankul.github.io/assets/docs/phev-supervisory-control-report.pdf) covers the comparison and the sources of the BMW figures.
