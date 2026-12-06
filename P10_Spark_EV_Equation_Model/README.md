# P10 - Equation-Based Simulink Model of the 2015 Chevrolet Spark EV

*M.Tech semester 1 project, IIT Madras (individual).*

A vehicle model rebuilt from its equations to reproduce the battery current, state of charge (SOC) and terminal voltage of a real EV tested on a chassis dynamometer at Argonne National Laboratory.

**Tools:** MATLAB, Simulink

## Model

Driver (feed-forward plus PI speed control), controller (motor torque-curve limit and regenerative braking), chassis, lumped-loss powertrain and a Thevenin battery model with SOC. The model runs four dynamometer cycles side by side (one lane per dataset).

## Results (from the report)

Average error over four dynamometer cycles, 0.49% in SOC, 6.4 A in current and 2.6 V in terminal voltage; speed-tracking RMSE 0.03-0.17 m/s.

| Cycle | SOC RMSE (%) | Current RMSE (A) | Voltage RMSE (V) |
|---|---|---|---|
| 61508010 | 0.487 | 14.04 | 4.91 |
| 61508013 | 0.401 | 3.36 | 2.07 |
| 61508014 | 0.458 | 5.90 | 1.02 |
| 61508015 | 0.608 | 2.22 | 2.43 |
| **Average** | **0.488** | **6.38** | **2.61** |

**Important:** the parameters were calibrated on these same four datasets, so these are fit results, not hold-out validation. The first version of the model had much larger errors (2.59% SOC, 57.1 A, 84.4 V) because the simulated car did not follow the test speed trace; the report documents the diagnosis.

## Run it

1. Download the four dynamometer test files for the 2015 Chevrolet Spark EV from the Argonne National Laboratory Downloadable Dynamometer Database and place them in `model/dataset/` with these names: `61508010_Test_Data.xlsx`, `61508013_Test_Data.xlsx`, `61508014_Test_Data.xlsx`, `61508015_Test_Data.xlsx`. (The data files are not redistributed here.)
2. Open MATLAB in `model/` and run:

```matlab
run_ev_rebuilt     % runs the model, prints RMSE and saves results_rebuilt/
```

## Contents

| Path | Description |
|---|---|
| `model/EV_rebuilt.slx` | Simulink model |
| `model/ev_params.m` | All parameters |
| `model/ev_load_dataset.m` | Loads the four dynamometer files |
| `model/run_ev_rebuilt.m` | Runs the model and reports the error |
| `model/build_ev_model.m` | Regenerates `EV_rebuilt.slx` from scratch (overwrites it) |
| `model/plot_saved_results.m` | Redraws the plots from saved results |
| `model/results_rebuilt/` | Results used in the report (RMSE table, saved runs, plots) |
| `report/` | Project report (PDF and editable Word version) |

Back to the [main README](../README.md).
