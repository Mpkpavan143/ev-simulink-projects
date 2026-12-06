# EV Powertrain and Power Electronics in Simulink

Fifteen electric-vehicle engineering projects in one repository.

- **P01 to P08** build an electric vehicle from the ground up in Simulink and Simscape: single
  converters and inverters, motor drives, a battery management system, a vehicle network, thermal
  management, and finally a **complete 480 V electric vehicle** with traction inverter, DC-DC
  converter, on-board charger and 12 V network.
- **P09 to P15** are course and personal projects with reports: BMS sensor fault detection, an
  equation-based model of a real EV, a 1.8 kW buck converter with an Altium PCB, lane-change yaw
  control, DC motor control on an STM32, a single-phase inverter and an ESP32 light remote.

![MATLAB R2026a](https://img.shields.io/badge/MATLAB-R2026a-orange)
![Simulink](https://img.shields.io/badge/Simulink-circuit--based-blue)
![Simscape Electrical](https://img.shields.io/badge/Simscape-Electrical-green)
![License MIT](https://img.shields.io/badge/license-MIT-lightgrey)

![Complete 480 V EV model](P08_Complete_EV_480V/results/ev_complete_480V_diagram.png)

## What makes P01 to P08 different
- **Circuit based, not code based.** Power stages are real Simscape circuits (switches, diodes,
  inductors, transformers, batteries, motors). Controllers are Simulink blocks. There are no
  MATLAB Function blocks; the `.m` files only place blocks, wire them and run the model.
- **Every model is verified by numbers.** Each build script simulates the model, measures it
  and writes the result to `results/build_log.txt`.
- **Automatic wiring check.** After building, the scripts confirm that every intended
  connection really exists (for example 110 of 110 in the full car).

## Highlights

| Area | Result (from the logs) |
|---|---|
| Complete EV | 10.10 km drive cycle, **212 Wh/km** including accessories, speed error 0.09 km/h rms |
| Traction inverter | Field oriented control with field weakening: 7000 rpm command reaches 7033 rpm, regeneration up to 255 A into the battery |
| On-board charger | 7.62 kW from the grid, **power factor 0.998**, current THD 5.9 %, efficiency 94.6 % |
| DC-DC converter | 480 V to 14 V phase-shifted full bridge, 14.2 V at 150 A, efficiency 89.5 % |
| Battery management | Kalman filter tracks the true charge (0.988 vs 0.988) while plain coulomb counting drifts to 0.812; cell imbalance 7.0 % to 0.91 % |
| Vehicle model (P10) | Equation-based 2015 Chevrolet Spark EV: average error 0.49 % SOC, 6.4 A, 2.6 V over four dynamometer cycles (fit result, not hold-out validation) |
| Sensor fault detection (P09) | All 7 injected sensor faults detected and isolated; no false alarm in the fault-free run (simulation only) |
| DC motor on STM32 (P13) | **Measured on a real bench:** PI control holds 100 RPM within 0.5 RPM, 0.825 s rise time, 0.5 % overshoot; speed estimated without an encoder to within about 2 to 7 % |
| Buck converter (P11) | 1.8 kW, 48 V to 13.5 V, two interleaved phases; Altium schematic and PCB; about 93 % efficiency (design estimate) |
| Inverter PWM | 11 variants: 180 and 120 degree conduction, SPWM, third harmonic, SVPWM, DPWM, trapezoidal, single, multiple, SHE, hysteresis |
| Motor control | Induction motor: V/f, FOC, DTC. PMSM: FOC with field weakening. BLDC: Hall sensor drive |

## Projects

### P01 to P08: Simulink and Simscape models built from scripts

| Project | Content | Run time |
|---|---|---|
| [P01 Three-phase inverter](P01_Three_Phase_Inverter) | 180 / 120 degree conduction and 9 PWM and control methods | about 2 min |
| [P02 Interleaved converters](P02_Interleaved_Converters) | Closed-loop interleaved boost, buck and bidirectional converters | about 2 min |
| [P03 Induction motor control](P03_Induction_Motor_Speed_Control) | Stator voltage, V/f open and closed loop, rotor resistance, FOC, DTC | about 22 min |
| [P04 Battery management](P04_Battery_Management_System) | State of charge (coulomb counting and Kalman filter), balancing, protection | under 1 min |
| [P05 PMSM and BLDC drives](P05_PMSM_BLDC_Drives) | Field oriented control with field weakening, Hall sensor BLDC | about 42 min |
| [P06 CAN vehicle network](P06_CAN_Vehicle_Network) | BMS, motor controller, vehicle control unit and dashboard on CAN | under 1 min |
| [P07 Battery thermal management](P07_Battery_Thermal_Management) | Liquid cooling, chiller, heater, power derating | under 1 min |
| [P08 Complete 480 V EV](P08_Complete_EV_480V) | Full vehicle plus detailed inverter, DC-DC and charger models | about 16 min |

### P09 to P15: course and personal projects

| Project | Content | Tools |
|---|---|---|
| [P09 BMS sensor fault detection](P09_BMS_Sensor_Fault_Detection) | Four-cell Li-ion BMS that detects and isolates faulty voltage and current sensors; IEEE-style report | MATLAB, Simulink |
| [P10 Spark EV model](P10_Spark_EV_Equation_Model) | Equation-based model of the 2015 Chevrolet Spark EV checked against Argonne dynamometer data | MATLAB, Simulink |
| [P11 Interleaved buck converter](P11_Interleaved_Buck_Converter_48V_13V5) | 1.8 kW, 48 V to 13.5 V: design report, Simulink model, Altium schematic and PCB | Altium Designer, Simulink |
| [P12 Lane-change yaw control](P12_Lane_Change_Yaw_Control) | PID and LQR yaw-moment control on a nonlinear bicycle model with Pacejka tyres; paper and LaTeX source | MATLAB, Simulink, Python |
| [P13 DC motor control on STM32](P13_DC_Motor_Speed_Control_STM32) | **Hardware.** PI speed control of a 12 V geared motor, with an encoder and sensorless; bench photos, scope plots, Simulink models and report | STM32, L298N, Simulink |
| [P14 Single-phase inverter](P14_Single_Phase_Full_Bridge_Inverter) | H-bridge with square-wave, PWM and multi-pulse gate control | Simulink, Simscape Electrical |
| [P15 ESP32 light control](P15_ESP32_Light_Control) | One-page web remote that switches a light through an ESP32 | HTML, ESP32 |

Each folder has its own README with the model, results and how to run it. The team projects (P09, P11,
P12, P13) were done with course teammates, and the reports list the authors.

Detailed numbers for every model are in [docs/RESULTS.md](docs/RESULTS.md).

## Flagship: complete 480 V EV

Open `P08_Complete_EV_480V/ev_complete_480V.slx`. Each box in the picture above is a subsystem.

| Real EV component | Subsystem |
|---|---|
| 480 V NMC battery pack (130 cells in series, about 72 kWh) | HV_Battery_Pack_480V |
| Fuse, contactors, pre-charge, DC link | HV_Junction_Box_and_Precharge |
| Traction inverter and 150 kW permanent magnet motor | Traction_Inverter_and_Motor |
| Motor speed controller | Motor_Speed_Controller |
| Vehicle control unit (torque limits, regeneration, brakes) | Vehicle_Control_Unit |
| Battery management system | Battery_Management_System |
| Gearbox, tyres, brakes, vehicle body | Transmission_Brakes_Vehicle_Body |
| Compressor, cabin heater, battery chiller | HV_Accessory_Loads |
| 480 V to 14 V DC-DC converter | DCDC_Converter_480V_to_14V |
| 12 V battery and 13 loads (lamps, ECUs, steering, pumps, fan, ...) | LV_12V_Battery_and_Loads |
| 7.2 kW on-board charger | OnBoard_Charger_7kW |
| Battery and motor cooling | Thermal_Management |
| Energy, consumption and range display | Energy_and_Range_Computer |

A long drive cannot be simulated with every transistor switching, so the full car uses averaged
converter models, and three separate models show the real switching circuits:
`ev_traction_inverter`, `ev_dcdc_psfb` and `ev_obc_pfc_charger`.

![Drive cycle and high voltage bus](P08_Complete_EV_480V/results/ev_complete_480V_drive_and_HV.png)

![Traction inverter with field weakening and regeneration](P08_Complete_EV_480V/results/ev_traction_inverter_response.png)

## Repository layout

```
P01_Three_Phase_Inverter/        build_P01.m, 11 models, results/
P02_Interleaved_Converters/      build_P02.m, 3 models, results/
P03_Induction_Motor_Speed_Control/
P04_Battery_Management_System/
P05_PMSM_BLDC_Drives/
P06_CAN_Vehicle_Network/
P07_Battery_Thermal_Management/
P08_Complete_EV_480V/            full car + inverter, DC-DC and charger models
P09_BMS_Sensor_Fault_Detection/  matlab/ (model and scripts), docs/ (report, slides)
P10_Spark_EV_Equation_Model/     model/ (model, parameters, results), report/
P11_Interleaved_Buck_Converter_48V_13V5/  simulation/, hardware/ (Altium), docs/
P12_Lane_Change_Yaw_Control/     Simulink model, paper/ (LaTeX and PDF)
P13_DC_Motor_Speed_Control_STM32/ models/, photos/, videos/, results/, docs/ (report)
P14_Single_Phase_Full_Bridge_Inverter/  four Simulink models
P15_ESP32_Light_Control/         index.html
common/                          small helper functions shared by all build scripts
docs/RESULTS.md                  detailed results and notes
```

## How to run

Requires MATLAB R2026a with Simulink, Simscape, Simscape Electrical, Simscape Driveline (P08)
and Vehicle Network Toolbox (P06).

```matlab
cd P01_Three_Phase_Inverter
build_P01          % builds, simulates, saves pictures and results/build_log.txt
```

The same pattern works for `build_P02` to `build_P08`. P09 to P15 have their own run instructions in their READMEs. You can also open any `.slx` file and
press **Run**. Running a build script again re-creates its models, so save your own edits under
a new name.

## Honest scope
P01 to P08:
- Parameters are typical engineering values, not data from one commercial vehicle.
- The drive cycle approximates the Indian MIDC shape, not the official table.
- Not modelled: DC fast charging, high voltage interlock, insulation monitoring.
- The 480 V pack sits at the top of the usual "400 V class"; most production EVs are 350 to 400 V
  or 800 V. The number of cells is a parameter.

P09 to P15:
- The Spark EV model (P10) was fitted on the same four dynamometer cycles it is checked against, so its
  errors are fit results; a hold-out test is still to be done. The dynamometer data files are not included.
- The BMS faults (P09) are injected in software and all results are simulated.
- The buck converter's loss and efficiency (P11) are design estimates, not measurements.
- The lane-change metrics (P12) come from a Python replica of the Simulink model.
- P13 is the one project measured on real hardware: one motor on a breadboard with an L298N driver. The sensorless estimate is only accurate to about 2 to 7 %, and some constants in the saved models differ from the report tables.
- The ESP32 folder (P15) holds the browser page only; the ESP32 firmware is not included yet.

## Roadmap
Bidirectional on-board charger for vehicle-to-grid, DC fast charger, sensorless PMSM control,
PMSM motor control on an STM32 board, traction control and torque vectoring, battery state of health
estimation, inverter loss and thermal study in PLECS.

## Author
**Munavath Pavan Kalyan**, M.Tech (Electric Vehicles), IIT Madras.

[LinkedIn](https://www.linkedin.com/in/m-kalyan-eee) · [Email](mailto:mpkkalyan@gmail.com) · [GitHub profile](https://github.com/Mpkpavan143)

Released under the MIT licence (see [LICENSE](LICENSE)).
