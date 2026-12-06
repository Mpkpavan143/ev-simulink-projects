# P13 - Closed-Loop Speed Control of a 12 V DC Geared Motor with Sensorless Speed Estimation

*M.Tech semester 1 project, IIT Madras (team of 4).*

Speed control of a brushed DC geared motor (GM25-370CA, 12 V, 170 RPM), first with encoder feedback and then with the encoder removed from the loop.

**Tools:** STM32 NUCLEO-F446RE, L298N motor driver, MATLAB/Simulink

## What was done

- Characterised the motor on the bench: armature resistance, no-load speed against voltage, starting current, speed against load torque and efficiency.
- Implemented a closed-loop PI speed controller and tested it with step-response and supply-voltage-disturbance tests, including a feed-forward compensation loop.
- Removed the encoder from the feedback path and estimated the speed from the motor voltage and current (voltage divider and low-side shunt resistor).

## Results (from the report)

- Armature resistance 30.33 Ω; speed varied linearly with voltage at about 15.4 RPM/V.
- The PI controller held 100 RPM within ±0.5 RPM, with 0.825 s rise time and 0.499% overshoot in the step test.
- Feed-forward compensation reduced the speed dip from a supply-voltage drop, with and without the encoder.
- The sensorless estimate followed the encoder speed to within about 2-7%.

## Contents

| Path | Description |
|---|---|
| `docs/Project_Report.pdf` | Full project report |

The report lists the authors of this project.

Back to the [main README](../README.md).
