# P14 - Single-Phase Full-Bridge Inverter: Square-Wave, PWM and Multi-Pulse Gate Control

Switch-level Simulink models of a single-phase H-bridge inverter driven by three different gate-pulse schemes, built to compare how each scheme shapes the AC output voltage.

**Tools:** MATLAB/Simulink, Simscape Electrical

## Power stage (all models)

- Four switching MOSFETs (Simscape *MOSFET (Ideal, Switching)*, 10 mΩ on-resistance) in an H-bridge.
- 100 V DC source and a resistive load (10 Ω; 100 Ω in `aquarate_model.slx`).
- Voltage sensing on the output and scopes for the waveforms.

## Models

| File | Gate control |
|---|---|
| `inventer.slx` | Square-wave operation: 50 Hz square-wave generators drive the complementary leg signals through comparators |
| `inventer_single_pwm.slx` | Adds carrier-based pulse-width modulation using repeating-sequence (carrier) signals compared against references |
| `pulse_generator_files/aquarate_model.slx` | Bridge with a separate pulse-generator subsystem (500 Hz generator and a 50 Hz reference, switch blocks) and multiple voltage sensors |
| `pulse_generator_files/multiPulse_generor_os_spwm.slx` | Multi-pulse / sinusoidal-PWM-style pulse generator (400 Hz generator and a 50 Hz reference) feeding the same bridge |

## Run it

Open a model in MATLAB/Simulink (Simscape Electrical required) and run the simulation. This folder contains the models only; no simulation results are included.

Back to the [main README](../README.md).
