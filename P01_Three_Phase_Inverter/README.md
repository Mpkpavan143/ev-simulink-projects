# P01 - Three-phase inverter

Three-phase voltage source inverter on a 480 V DC bus with an R-L load at 50 Hz, built from IGBT-type switches and diodes. Covers both conduction modes and nine PWM and control methods.

**Models:** `inv_180deg`, `inv_120deg`, `inv_spwm`, `inv_thipwm`, `inv_svpwm`, `inv_dpwm`, `inv_trapezoidal`, `inv_single_pwm`, `inv_multiple_pwm`, `inv_she_pwm`, `inv_hysteresis`

## Key results
- 180 degree conduction: 372.9 V line fundamental, current THD 8.4 %
- 120 degree conduction: 312.6 V, current THD 17.8 %
- Sinusoidal PWM: 263.0 V, current THD 0.9 %
- Space vector PWM: 322.1 V, current THD 0.7 % (about 22 % more voltage than sinusoidal PWM)
- Hysteresis current control: current THD 2.9 %
- Selective harmonic elimination removes the 5th and 7th harmonics (0.1 % and 0.2 %)

![Space vector PWM waveforms](results/inv_svpwm_waveforms.png)

## Run

```matlab
cd P01_Three_Phase_Inverter
build_P01
```

Run time: about 2 minutes. Results and pictures are written to `results/`. Back to the [main README](../README.md).
