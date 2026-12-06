# P07 - Battery thermal management

Battery pack thermal model with liquid cooling, chiller and heater, and power derating when the pack is too hot or too cold.

**Models:** `btms_hot_nocooling`, `btms_hot_liquid`, `btms_cold_heating`

## Key results
- Hot day without cooling: pack reaches 51.7 degC and power is derated to 0.66
- Hot day with liquid cooling: peak 39.5 degC, no derating
- Cold start at -10 degC: heater warms the pack to about 20 degC

![Liquid cooling on a hot day](results/btms_hot_liquid_response.png)

## Run

```matlab
cd P07_Battery_Thermal_Management
build_P07
```

Run time: under 1 minute. Results and pictures are written to `results/`. Back to the [main README](../README.md).
