# P09 - Sensor Fault Detection and Isolation in a Battery Management System

*M.Tech semester 1 project, IIT Madras (team of 3).*

A simulated battery management system (BMS) for a four-cell series lithium-ion pack that detects, isolates and reacts to faulty voltage and current sensors. Left unhandled, such faults corrupt the state of charge (SOC) and the protection decisions.

**Tools:** MATLAB, Simulink (standard blocks only)

## What it does

- **Pack model:** second-order (2-RC) equivalent circuit per cell with a lumped thermal model; the cells differ in capacity, resistance and starting charge.
- **Twelve BMS subsystems:** model-based SOC estimation, resistance and capacity SOH estimation, passive balancing, fan control, protection and current limiting, plus the fault logic below.
- **Fault injection:** offset, drift, noise, dropout and stuck-at on a cell-voltage sensor, and offset on the current sensor. Faults are set from a script or from live dashboard sliders.
- **Detection and isolation:** the residual between measured and estimated cell voltage is checked with persistence, CUSUM and gross-error tests. The SOC correction is frozen while a sensor is suspect, and the fault is isolated as a cell-voltage or current sensor.
- **Supervisor:** four states (normal, warning, supply stopped, recheck). It warns the operator, stops the supply if the warning is not acknowledged within 120 s, keeps the pack running at half current if it is, and returns to normal after the sensor is replaced and rechecked.

## Results (from the report)

- All 7 injected faults were detected and isolated correctly, with detection delays of 0 s to 251 s.
- The fault-free run raised no false alarm (largest residual 11.5 mV against a 50 mV threshold).
- SOC error was at most 0.75% after the 300 s warm-up.

These are simulation results; faults are injected in software and no hardware was used.

## Run it

Open MATLAB in `matlab/` and run:

```matlab
bms_pack_main      % builds BMS_pack.slx, runs the fault tests, prints the results table and saves the graphs
bms_pack_live      % live dashboard with fault sliders
bms_export_subsystems   % saves a picture of every subsystem
```

## Contents

| Path | Description |
|---|---|
| `matlab/` | Simulink model `BMS_pack.slx` and the MATLAB scripts |
| `docs/BMS_IEEE_Report.pdf` | IEEE-style report (Word version alongside) |
| `docs/BMS_Final_Presentation.pptx` | Presentation slides |

The report lists the authors of this project.

Back to the [main README](../README.md).
