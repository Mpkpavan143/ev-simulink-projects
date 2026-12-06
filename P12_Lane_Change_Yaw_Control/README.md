# P12 - Lane-Change Yaw Control with PID and LQR

*M.Tech semester 1 project, IIT Madras (team of 3).*

Active yaw-moment control to shrink the roughly 0.09 s lag between the driver's steering input and the car's yaw rate. A PID controller and an LQR are compared with the uncontrolled car in a single and a double lane change.

**Tools:** MATLAB/Simulink, Python, LaTeX

## Model and controllers

- Nonlinear two-degree-of-freedom single-track (bicycle) model with Pacejka tyres at a constant 20 m/s; the corrective yaw moment is the control input and the demanded yaw rate is derived from the steering angle.
- PID on the yaw-rate error (separate gain sets for the two manoeuvres).
- LQR on yaw rate and side-slip angle, weights chosen by Bryson's rule, one gain set for both manoeuvres.

## Results (from the paper)

- The LQR cut the yaw-rate lag from 0.087 s to 0.056 s in both the single and the double lane change with one set of gains, gave the lowest side-slip angle (0.696° against 0.749° for the uncontrolled car in the single lane change) and needed a peak yaw moment of 673 N·m.
- The PID reached the smallest lag in the double lane change (0.048 s) but needed 859 N·m and separate gains for each manoeuvre.

## Limitations (stated in the paper)

- The metrics in the tables were computed with a **Python replica** of the Simulink model, not in MATLAB.
- Ideal actuator and sensors, constant speed and constant tyre-road friction, no integral action in the LQR, and only two manoeuvres at one speed.

## Contents

| Path | Description |
|---|---|
| `Model_revised_04.slx` | Simulink model |
| `paper/` | LaTeX source (`Final_paper_LaneChange_YawControl.tex`), bibliography, IEEEtran class and the compiled PDF |
| `paper/Figures/` | Figures used in the paper |

The paper lists the authors of this project.

Back to the [main README](../README.md).
