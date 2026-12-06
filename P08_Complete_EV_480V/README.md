# P08 - Complete 480 V electric vehicle

A complete electric vehicle: 480 V battery pack, contactors and pre-charge, traction inverter and motor, speed controller, vehicle control unit, BMS, gearbox and vehicle body, HV accessories, DC-DC converter, 12 V network, on-board charger and thermal management. Three extra models show the inverter, DC-DC converter and charger with every switch modelled.

**Models:** `ev_complete_480V` (whole car, drive cycle then AC charging), `ev_traction_inverter`, `ev_dcdc_psfb`, `ev_obc_pfc_charger`

## Key results
- Drive cycle: 10.10 km, 212 Wh/km including accessories, speed error 0.09 km/h rms, no BMS faults
- Charging after the drive: state of charge 77.2 % to 77.9 %
- Inverter: 4000 / 7000 rpm commands reach 4029 / 7033 rpm; regeneration up to 255 A
- DC-DC: 14.2 V at 50 A and 150 A, efficiency 89.5 % at 150 A
- Charger: 7.62 kW from the grid, power factor 0.998, THD 5.9 %, efficiency 94.6 %

![The complete vehicle model](results/ev_complete_480V_diagram.png)

## Run

```matlab
cd P08_Complete_EV_480V
build_P08
```

Run one model only, for example the DC-DC converter:

```matlab
build_P08({'ev_dcdc_psfb'})
```

Run time: about 16 minutes (all four models). Results and pictures are written to `results/`. Back to the [main README](../README.md).
