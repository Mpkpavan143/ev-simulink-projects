# P02 - Closed-loop interleaved converters

Interleaved DC-DC converters at 20 kHz with an outer voltage loop, one current loop per phase and phase-shifted carriers. The phase currents share equally and the ripple cancels.

**Models:** `ilc_boost2` (2-phase boost, 200 to 480 V), `ilc_buck3` (3-phase buck, 480 to 200 V), `ilc_bidir2` (2-phase bidirectional)

## Key results
- Boost: 480.00 V output, 0.21 V peak-to-peak ripple, phase ripple 12.0 A vs total 4.5 A
- Buck: 200.00 V output, 0.22 V ripple, phase ripple 14.8 A vs total 4.9 A
- Bidirectional: 480.00 V bus held in both power directions, 0.24 V ripple

![Interleaved boost converter response](results/ilc_boost2_response.png)

## Run

```matlab
cd P02_Interleaved_Converters
build_P02
```

Run time: about 2 minutes. Results and pictures are written to `results/`. Back to the [main README](../README.md).
