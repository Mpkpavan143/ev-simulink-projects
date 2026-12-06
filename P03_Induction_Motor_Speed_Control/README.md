# P03 - Induction motor speed control

Six speed control methods for a 7.5 kW, 400 V, 4-pole induction motor, from scalar control to field oriented and direct torque control.

**Models:** `im_stator_voltage`, `im_vf_open`, `im_vf_closed`, `im_rotor_resistance`, `im_foc`, `im_dtc`

## Key results
- Stator voltage control: 100 / 70 / 50 % voltage gives 1444 / 1383 / 1257 rpm
- V/f closed loop: 700 rpm gives 701.2, 1200 rpm gives 1201.6, and 1200.0 under 30 Nm load
- Rotor resistance: 8 / 4 / 1.5 / 0 ohm gives 1071 / 1267 / 1390 / 1463 rpm
- Field oriented control: 1000 rpm gives 1010.8 (no load) and 988.1 (25 Nm); reverse -500 rpm gives -499.9
- Direct torque control: 1000 rpm gives 1009.9 and 988.9 (25 Nm)

![Field oriented control response](results/im_foc_response.png)

## Run

```matlab
cd P03_Induction_Motor_Speed_Control
build_P03
```

Run time: about 22 minutes. Results and pictures are written to `results/`. Back to the [main README](../README.md).
