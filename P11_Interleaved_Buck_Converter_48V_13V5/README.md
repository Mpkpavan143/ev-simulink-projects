# P11 - 1.8 kW Two-Phase Interleaved Synchronous Buck Converter, 48 V to 13.5 V

*M.Tech semester 1 project, IIT Madras (team of 3).*

A high-current DC/DC converter to supply the 12 V board net of a 48 V mild-hybrid vehicle. Two interleaved phases share the current, lower the ripple and spread the heat.

**Tools:** Altium Designer, MATLAB/Simulink

## Design

| Parameter | Value |
|---|---|
| Input voltage | 36-54 V |
| Output | 13.5 V, about 133 A (1.8 kW) |
| Switching frequency | 200 kHz per phase, 180° phase shift |
| Duty ratio | 0.28 |
| Inductor | 3.3 µH per phase (calculated ripple 19.18 A peak-to-peak, within the 30% target) |
| MOSFETs | STP100N8F6 |
| Gate drivers | UCC27282 |
| Estimated total loss | about 135 W (about 93% efficiency) |

Input and output capacitors are sized from 1% ripple limits. The loss and efficiency figures are design **estimates** from calculation; this folder contains no measured results.

## Contents

| Path | Description |
|---|---|
| `docs/Project_Report.pdf` | Design report |
| `docs/Project_Presentation.pptx` | Presentation slides |
| `simulation/interleaved_buck.slx` | Simulink model of the converter |
| `hardware/power_stage/` | Altium schematic, PCB layout and libraries of the power stage; `PCB.xlsx` |
| `hardware/gate_driver/` | Altium project for the gate-driver board (schematic, PCB, BOM and libraries) |

The report lists the authors of this project.

Back to the [main README](../README.md).
