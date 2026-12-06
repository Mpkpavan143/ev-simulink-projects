# P05 - PMSM and BLDC drives

Permanent magnet motor drives built from switching circuits: field oriented control with field weakening for a PMSM, and a Hall sensor six-step drive for a BLDC motor.

**Models:** `pmsm_foc`, `bldc_hall`

## Key results
- PMSM: 3000 rpm command gives 3047 rpm, 5000 rpm (field weakening) gives 5015 rpm, 35 Nm load gives 35.4 Nm
- PMSM regeneration returns up to 78 A to the battery
- BLDC: 2000 rpm gives 2056 rpm (no load) and 1982 rpm (5 Nm); 3000 rpm gives 2995 rpm

![PMSM field oriented control](results/pmsm_foc_response.png)

## Run

```matlab
cd P05_PMSM_BLDC_Drives
build_P05
```

Run time: about 42 minutes. Results and pictures are written to `results/`. Back to the [main README](../README.md).
