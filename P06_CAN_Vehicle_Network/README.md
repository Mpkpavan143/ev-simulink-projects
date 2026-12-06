# P06 - CAN vehicle network

BMS, motor controller, vehicle control unit and dashboard exchanging packed CAN frames with alive counters, including loss-of-communication handling.

**Models:** `can_vehicle_network`

## Key results
- Top speed 119.8 km/h, dashboard speed error at most 0.01 km/h
- When the BMS stops transmitting at 45 s, the loss is detected at 45.10 s and the vehicle enters limp-home mode

![CAN network response](results/can_vehicle_network_response.png)

## Run

```matlab
cd P06_CAN_Vehicle_Network
build_P06
```

Run time: under 1 minute. Results and pictures are written to `results/`. Back to the [main README](../README.md).
