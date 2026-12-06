# EV Engineering Projects in Simulink (MATLAB R2026a)

All power circuits are built from Simscape circuit blocks (switches, diodes, R, L, C,
motors, batteries). All controllers are built from Simulink blocks. There are no
MATLAB Function blocks. The `.m` files only place the blocks, wire them, run the
model and save the pictures.

## 1. How to run

In the MATLAB R2026a Command Window:

```matlab
cd P01_Three_Phase_Inverter     % folder of this repository
build_P01
```

Use the same pattern for the other folders (`build_P02` ... `build_P08`).
Each build script:

1. creates the `.slx` models in its folder,
2. simulates them,
3. saves the circuit picture and waveforms in `results\`,
4. writes one summary line per model in `results\build_log.txt`.

To study a model, just open the `.slx` file and press **Run**. The parameters are
stored inside the model (Model Explorer > Model Workspace).

> **Important:** running a build script again deletes and re-creates its `.slx`
> files. If you edit a model by hand, save it under a new name.

Toolboxes used: Simulink, Simscape, Simscape Electrical, Simscape Driveline (P08)
and Vehicle Network Toolbox (P06).

## 2. Project list

| Folder | Models | What it covers | Run time on your PC |
|---|---|---|---|
| P01_Three_Phase_Inverter | 11 | 180 and 120 degree conduction, 9 PWM / control methods | about 2 min |
| P02_Interleaved_Converters | 3 | Closed-loop interleaved boost, buck, bidirectional | about 2 min |
| P03_Induction_Motor_Speed_Control | 6 | Stator voltage, V/f open and closed loop, rotor resistance, FOC, DTC | about 22 min |
| P04_Battery_Management_System | 2 | SOC (coulomb count and EKF), balancing, protection | under 1 min |
| P05_PMSM_BLDC_Drives | 2 | PMSM field oriented control, BLDC with Hall sensors | about 42 min |
| P06_CAN_Vehicle_Network | 1 | BMS, motor controller, VCU, dashboard on CAN | under 1 min |
| P07_Battery_Thermal_Management | 3 | Liquid cooling, chiller, heater, derating | under 1 min |
| P08_Complete_EV_480V | 4 | Complete 480 V electric vehicle | about 16 min |

`common\` holds the small helper functions used by all build scripts. Keep it next
to the project folders.

## 3. P01 - Three phase inverter (480 V DC, R-L load, 50 Hz)

| Model | Method | Line voltage fundamental (Vrms) | Current THD |
|---|---|---|---|
| inv_180deg | 180 degree conduction | 372.9 | 8.4 % |
| inv_120deg | 120 degree conduction | 312.6 | 17.8 % |
| inv_spwm | Sinusoidal PWM | 263.0 | 0.9 % |
| inv_thipwm | Third harmonic injection PWM | 322.0 | 0.7 % |
| inv_svpwm | Space vector PWM | 322.1 | 0.7 % |
| inv_dpwm | Discontinuous PWM (fewer switchings) | 322.2 | 0.8 % |
| inv_trapezoidal | Trapezoidal PWM | 277.1 | 1.8 % |
| inv_single_pwm | Single pulse width modulation | 336.4 | 13.3 % |
| inv_multiple_pwm | Multiple pulse width modulation | 225.8 | 19.4 % |
| inv_she_pwm | Selective harmonic elimination (5th, 7th removed) | 234.1 | 15.7 % |
| inv_hysteresis | Hysteresis current control | 215.8 | 2.9 % |

What to notice: third harmonic injection and SVPWM stay linear up to a modulation
index of about 1.15, sinusoidal PWM only up to 1.0. In these runs (1.1 against 0.9)
they give about 22 % more voltage with equally clean current.

## 4. P02 - Closed loop interleaved converters (10 kW class, 20 kHz)

| Model | Converter | Output | Voltage ripple | Phase ripple / total ripple |
|---|---|---|---|---|
| ilc_boost2 | 2 phase boost, 200 to 480 V | 480.00 V | 0.21 Vpp | 12.0 A / 4.5 A |
| ilc_buck3 | 3 phase buck, 480 to 200 V | 200.00 V | 0.22 Vpp | 14.8 A / 4.9 A |
| ilc_bidir2 | 2 phase bidirectional, 200 V battery and 480 V bus | 480.00 V | 0.24 Vpp | 11.8 A / 3.9 A |

Each has an outer voltage loop, one current loop per phase and phase-shifted carriers.
The phase currents share equally.

## 5. P03 - Induction motor speed control (7.5 kW, 400 V, 4 pole)

| Model | Result |
|---|---|
| im_stator_voltage | 100 / 70 / 50 % voltage gives 1444 / 1383 / 1257 rpm (fan load) |
| im_vf_open | 744 rpm at 25 Hz, 1494 rpm at 50 Hz, 1464 rpm with 30 Nm |
| im_vf_closed | 700 rpm gives 701.2, 1200 gives 1201.6, 1200.0 with 30 Nm |
| im_rotor_resistance | 8 / 4 / 1.5 / 0 ohm external gives 1071 / 1267 / 1390 / 1463 rpm |
| im_foc | 1000 rpm gives 1010.8 (no load), 988.1 (25 Nm); -500 gives -499.9 |
| im_dtc | 1000 rpm gives 1009.9 (no load), 988.9 (25 Nm); -500 gives -499.9 |

## 6. P04 - Battery management system (6 cells in series)

- `bms_soc_balancing`: cell spread falls from 7.0 % to 0.91 %. At the end the true
  SOC is 0.988, the Extended Kalman Filter reads 0.988 and plain coulomb counting
  (started from a wrong value, with a sensor offset) reads 0.812.
- `bms_protection`: over-current, over-voltage, under-voltage and over-temperature
  faults each trip the contactor and are reported as fault codes.

## 7. P05 - PMSM and BLDC drives

- `pmsm_foc` (480 V interior PMSM, 10 kHz SVPWM, field oriented speed control):
  3000 rpm command gives 3047 rpm, 5000 rpm (field weakening) gives 5015 rpm and
  1000 rpm gives 982 rpm (still settling). With a 35 Nm load the torque is 35.4 Nm.
  Regeneration returns up to 78 A to the battery.
- `bldc_hall` (48 V BLDC, Hall sensor six step commutation): 2000 rpm command gives
  2056 rpm without load and 1982 rpm with 5 Nm; 3000 rpm gives 2995 rpm. Phase
  current is limited to about 90 A. From 2000 to 3000 rpm under load the duty cycle
  reaches its 0.95 limit, so the speed lags the ramp and arrives a little late.

## 8. P06 - CAN vehicle network

Four controllers exchange packed CAN frames with alive counters. Top speed 119.8 km/h,
dashboard speed error at most 0.01 km/h. When the BMS goes silent at 45 s the loss is
detected at 45.10 s and the car goes to limp-home.

## 9. P07 - Battery thermal management

| Case | Result |
|---|---|
| btms_hot_nocooling (40 degC day) | battery reaches 51.7 degC, power derated to 0.66 |
| btms_hot_liquid | peak 39.5 degC, ends at 32.3 degC, no derating, 1.54 kWh used |
| btms_cold_heating (-10 degC) | warms to about 20 degC, 2.47 kWh used |

## 10. P08 - Complete 480 V electric vehicle

### 10.1 Real EV components and where they are

Open `ev_complete_480V.slx`.

| Component in a real EV | Subsystem in the model |
|---|---|
| High voltage battery: 130 series NMC cells, 150 Ah, about 72 kWh | HV_Battery_Pack_480V |
| Main fuse, contactors, pre-charge relay and resistor, DC link capacitor, discharge resistor | HV_Junction_Box_and_Precharge |
| Traction inverter and 150 kW / 310 Nm permanent magnet motor | Traction_Inverter_and_Motor |
| Motor speed controller (PI with feed-forward) | Motor_Speed_Controller |
| Vehicle control unit: torque limits, regeneration, friction brakes, brake lamp | Vehicle_Control_Unit |
| BMS: SOC, protection, contactor sequence, power limits, charging control | Battery_Management_System |
| Reduction gear and differential (9:1), 4 tyres, brakes, 1800 kg vehicle body | Transmission_Brakes_Vehicle_Body |
| High voltage accessories: AC compressor, PTC cabin heater, battery chiller / heater | HV_Accessory_Loads |
| 480 V to 14 V DC-DC converter | DCDC_Converter_480V_to_14V |
| 12 V battery and 13 loads: headlights, tail lamps, brake lamps, infotainment, ECUs, power steering, wipers, coolant pumps, radiator fan, blower, horn, seats / USB, brake vacuum pump | LV_12V_Battery_and_Loads |
| 7.2 kW on-board charger | OnBoard_Charger_7kW |
| Battery and motor temperature, chiller thermostat, fan | Thermal_Management |
| Dashboard: energy, odometer, consumption, range | Energy_and_Range_Computer |
| Driving schedule and road slope | Drive_Cycle_and_Road |

About the voltage: 130 cells give about 481 V nominal (about 517 V at 80 % SOC).
This is at the top of what is normally called the 400 V class; many mainstream EVs
are around 350-400 V and fast-charging platforms are around 800 V. If you change the
cell count `Ns`, also change the BMS voltage limits and the charger voltage `Vcv`.

### 10.2 Why there are four models

A long drive cannot be simulated with every transistor switching. So the full car
uses averaged models of the inverter, DC-DC and charger, and three separate models
show the switching circuits in detail.

| Model | Content | Verified result |
|---|---|---|
| ev_complete_480V | MIDC-type cycle 0-1180 s, then AC charging until 1500 s | speed error 0.09 km/h rms, 89.9 km/h top, 10.10 km, 212 Wh/km including all accessories, SOC 80 to 77.2 %, then 77.9 % after charging, no faults |
| ev_traction_inverter | 6 IGBTs, 10 kHz space vector PWM, field oriented control, MTPA, field weakening, regen | 4000 / 7000 rpm commands give 4029 / 7033 rpm, 2000 gives 1973 (still settling when the run ends); phase current up to 367 A, regeneration up to 255 A into the battery |
| ev_dcdc_psfb | Phase shifted full bridge, 50 kHz, 22:1 transformer | 14.2 V at 50 A and 150 A, duty 0.75, efficiency 89.5 % at 150 A |
| ev_obc_pfc_charger | Diode bridge, boost PFC, buck CC-CV | 7.62 kW from the grid, power factor 0.998, current THD 5.9 %, efficiency 94.6 % |

## 11. Honest limits of these models

- Parameter values are typical engineering values, not data from one commercial car.
- The drive cycle is an approximation of the Indian MIDC shape, not the official table.
- Averaged models in the full car do not show switching ripple or switching losses.
- Not modelled: DC fast charging, high voltage interlock loop, insulation monitoring.
- `ev_dcdc_psfb`: at light load (50 A) a small oscillation remains
  (0.18 Vpp). It was 0.30 Vpp before the solver step was halved, which points to the
  PWM resolution. After the 50 to 150 A load step the output dips to 12.42 V for a
  moment; in the car the 12 V battery is there to support this.
- Layout, zero-crossing and solver warnings in the Command Window do not stop a run.

## 12. Suggested next projects

1. Bidirectional on-board charger with vehicle-to-grid (totem pole PFC + dual active bridge)
2. DC fast charger (Vienna rectifier + isolated DC-DC)
3. Solar MPPT charging station
4. Run the motor FOC on an STM32 board (processor / hardware in the loop)
5. Sensorless PMSM control (sliding mode or flux observer)
6. Traction control and torque vectoring (Vehicle Dynamics Blockset)
7. Battery state of health estimation
8. Inverter loss and temperature study in PLECS

For a job application, the strongest set to explain in an interview is P08, then P05,
P04 and P06. Change a parameter, predict the result, run it and explain the difference.

## 13. Pictures

Circuit of the complete car (each box is a subsystem you can open):

![Complete 480 V EV](P08_Complete_EV_480V/results/ev_complete_480V_diagram.png)

Drive cycle, battery and DC link of the complete car:

![EV drive and HV](P08_Complete_EV_480V/results/ev_complete_480V_drive_and_HV.png)

Traction inverter with field oriented control, field weakening and regeneration:

![Traction inverter](P08_Complete_EV_480V/results/ev_traction_inverter_response.png)

Space vector PWM inverter waveforms:

![SVPWM](P01_Three_Phase_Inverter/results/inv_svpwm_waveforms.png)

PMSM field oriented control:

![PMSM FOC](P05_PMSM_BLDC_Drives/results/pmsm_foc_response.png)

## 14. Requirements

MATLAB R2026a with Simulink, Simscape, Simscape Electrical, Simscape Driveline (P08)
and Vehicle Network Toolbox (P06). Open the `.slx` files directly, or run the
`build_P0x.m` scripts to regenerate them.
