# P13 - Closed-Loop Speed Control of a 12 V DC Geared Motor with Sensorless Speed Estimation

*M.Tech semester 1 lab project (ED5211 E-Mobility Lab), IIT Madras, team of 4. This is a **hardware** project: every result below was measured on a bench with a real motor.*

Speed control of a brushed DC geared motor (GM25-370CA-12560-21EN, 12 V, 170 RPM), first with encoder feedback and then with the encoder removed from the loop. The controller is built in Simulink and runs on the STM32 board in External mode.

**Tools:** STM32 NUCLEO-F446RE, L298N motor driver, MATLAB/Simulink (STM32 support package, External mode), oscilloscope, multimeters, tachometer, bench supply

![Experimental setup](photos/01_breadboard_wiring_overview.jpg)

## What was done

1. **Motor characterisation** on the bench: armature resistance, no-load speed against voltage and PWM duty, starting current, speed against load torque, and efficiency.
2. **Closed-loop PI speed control** with the encoder, tested with a step response and a supply-voltage disturbance, with and without a feed-forward loop that divides the commanded voltage by the measured supply voltage.
3. **Sensorless speed estimation**: the encoder is removed from the feedback path and the speed is estimated from the motor voltage and current (voltage dividers and a low-side shunt resistor). The encoder stays connected only to check the estimate.

## Measured results

| Test | Result |
|---|---|
| Armature resistance | 30.33 Ω (average of five readings) |
| No-load speed against voltage | Linear, about 15.4 RPM/V; 153.8 RPM (tachometer) and 154.7 RPM (encoder) at 10.46 V |
| Starting current | 357 mA against 50 mA at steady state; 11 V / 357 mA = 30.8 Ω, which agrees with the stalled-rotor resistance |
| Speed against load | 124 RPM at 0.0077 N·m falling to 93 RPM at 0.0231 N·m |
| Efficiency | Low: peak about 12 % at 0.019 N·m (Table 21 of the report) |
| PI controller (Kp = 0.2761, Ki = 1.49) | Holds 100 RPM within ±0.5 RPM |
| Step response, 60 to 140 RPM | Rise time 0.825 s, overshoot 0.499 %, zero steady-state error |
| Supply-voltage drop, encoder feedback | Speed dip of 3.6 RPM (3 %) without feed-forward, almost none with it |
| Supply-voltage drop, sensorless | Dip of about 10 % without feed-forward, about 4 % with it |
| Sensorless estimate against encoder | Within about 2 to 3 % at 60 and 100 RPM, about 7 % at 140 RPM |

## Plots from the experiments

| | |
|---|---|
| ![Speed against terminal voltage](results/speed_vs_voltage.png) | ![Speed against load torque](results/speed_vs_load_torque.png) |
| No-load speed against terminal voltage; the tachometer and encoder curves lie on top of each other | Speed against load torque |
| ![Step response with encoder](results/step_response_encoder.png) | ![Sensorless step response](results/step_response_sensorless.png) |
| Step response with encoder feedback | Step response with the estimated speed (noisier) |
| ![Disturbance without feed-forward](results/disturbance_encoder_without_feedforward.png) | ![Disturbance with feed-forward](results/disturbance_encoder_with_feedforward.png) |
| Supply drop, encoder feedback, without feed-forward | The same test with feed-forward |
| ![Sensorless disturbance without feed-forward](results/disturbance_sensorless_without_feedforward.png) | ![Sensorless disturbance with feed-forward](results/disturbance_sensorless_with_feedforward.png) |
| Supply drop, sensorless, without feed-forward | The same test with feed-forward |
| ![Estimated speed against encoder speed](results/sensorless_vs_encoder_speed.png) | ![Starting current on the oscilloscope](results/starting_current_scope.png) |
| Estimated speed against encoder speed at 60, 100 and 140 RPM | Starting current captured on the oscilloscope |

The efficiency plot is in `results/efficiency_vs_load_torque.png` and the circuit diagram in `results/circuit_diagram.png`.

## Bench photos and recordings

| | |
|---|---|
| ![Bench setup](photos/02_bench_setup_supply_multimeter_scope_probes.jpg) | ![Load test](photos/04_load_test_coupled_motor_variable_resistors_2.jpg) |
| Bench with supply, multimeter and probes | Load test: the motor shaft is coupled to a second machine, with variable resistance boxes on the bench |
| ![No-load speed with tachometer](photos/07_no_load_speed_tachometer_1.jpg) | ![Full bench view](photos/09_no_load_speed_full_bench_view.jpg) |
| No-load speed read with a tachometer | Full bench: oscilloscope, supply, STM32, driver, motor and laptop |

All nine photos are in [`photos/`](photos). Three short recordings of the laptop scope during runs on the bench (12 V supply, STM32 and driver next to it) are in [`videos/`](videos): [bench_run_1.mp4](videos/bench_run_1.mp4), [bench_run_2.mp4](videos/bench_run_2.mp4) and [bench_run_3.mp4](videos/bench_run_3.mp4). They have no audio.

## How it works

- **PWM and driver.** TIM1 channel 1 (PA8) sends about 16 kHz PWM to the L298N ENA pin; PA0 sets the direction. The average motor voltage is the duty ratio times the supply, minus the L298N drop.
- **Encoder speed.** TIM4 in encoder mode counts the pulses. With 12 pulses per revolution, 4x decoding, a 21:1 gearbox and a 0.1 s sample time, RPM = 0.59524 × (count change).
- **PI controller.** A discrete PI controller with anti-windup clamping turns the speed error into a duty ratio between 0 and 100 %.
- **Feed-forward.** The commanded voltage (back-EMF term plus the PI output) is divided by the measured supply voltage, so a supply drop raises the duty automatically.
- **Sensing for the sensorless mode.** Voltage dividers (33 kΩ and 10 kΩ, ratio 0.2326) bring the motor and supply voltages into the 0 to 3.3 V ADC range, and a low-side shunt gives the motor current. A first-order low-pass filter removes the PWM ripple.
- **Speed estimator.** Back-EMF = Va − Ia·Ra, speed = back-EMF / Ke. The estimate is most accurate at higher speeds, where the back-EMF is large compared with the Ia·Ra term.

## Contents

| Path | Description |
|---|---|
| `docs/Project_Report.pdf` | Full project report (42 pages) with the procedure, circuit, pin configuration and all tables |
| `models/Batch2_OpenLoop.slx` | Open-loop model used for the characterisation tests |
| `models/Batch2_ClosedLoop.slx` | Encoder-based PI speed control |
| `models/Batch2_Feed_Forward.slx` | PI control with the supply-voltage feed-forward loop |
| `models/Batch2_SensorLess.slx` | Sensorless speed estimation and control |
| `results/` | Plots taken from the experiments and the circuit diagram |
| `photos/` | Photographs of the bench and the tests |
| `videos/` | Short recordings of the laptop scope during runs |

## Honest limits

- The results are from one motor on a breadboard setup with a low-cost L298N driver. Efficiency is low (below about 12 %), partly because of the driver.
- The sensorless estimate is sensitive to the armature resistance and to the current measurement. The low-side shunt sees the return current mainly during the PWM on-time, so the estimate reads high at low duty. The report lists a more accurate current sensor, a calibrated resistance and faster ADC sampling as improvements.
- Some constants in the `.slx` files (for example the estimator gain and the current-gain constant) differ from the values printed in the report tables. The report is the reference for the reported numbers.
- The models run on the STM32 NUCLEO-F446RE with the MathWorks STM32 support package, so running them needs the same hardware and wiring (see Section 5 of the report).

The report lists the authors of this project.

Back to the [main README](../README.md).
