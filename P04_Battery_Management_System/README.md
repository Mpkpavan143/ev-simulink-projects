# P04 - Battery management system

Battery management for a series cell string: state of charge estimation, cell balancing and protection with fault codes.

**Models:** `bms_soc_balancing`, `bms_protection`

## Key results
- Cell imbalance falls from 7.0 % to 0.91 % with balancing
- Extended Kalman Filter reads 0.988 against a true 0.988, while coulomb counting (wrong start value and sensor offset) reads 0.812
- Over-current, over-voltage, under-voltage and over-temperature each trip the contactor with a fault code

![State of charge and balancing](results/bms_soc_balancing_response.png)

## Run

```matlab
cd P04_Battery_Management_System
build_P04
```

Run time: under 1 minute. Results and pictures are written to `results/`. Back to the [main README](../README.md).
