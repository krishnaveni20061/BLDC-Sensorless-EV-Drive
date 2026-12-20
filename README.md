# Sensorless Speed Control of a BLDC Motor for Electric Vehicles

MATLAB/Simulink based sensorless speed control drive for a Brushless DC (BLDC) motor used in electric vehicles (EVs). The system combines an **Adaptive Controller** and **Battery Monitoring** to improve motor performance and battery utilization.

## Overview

Conventional BLDC drives depend on Hall-effect position sensors and fixed-gain controllers. This adds cost, wiring and failure points, and performs poorly when the load changes. This project addresses these problems by:

- **Sensorless control**: rotor position and speed are estimated from the motor's back-EMF, so no physical speed sensor is needed. This reduces cost and improves reliability.
- **Adaptive Controller**: automatically adjusts the control action under varying load conditions for stable and accurate speed.
- **Battery Monitoring**: continuously tracks State of Charge (SOC) and voltage to improve safety and efficiency.

## System Block Diagram

```
Battery Pack -> Battery Monitoring -> 3-Phase Inverter -> BLDC Motor
                      |                                       |
                      v                                       v
               Adaptive Controller <------ Sensorless Estimator (back-EMF)
                      ^
                      |
              Speed Reference
```

## Repository Contents

| File | Description |
|---|---|
| `bldc_sensorless_drive.slx` | Simulink model of the complete drive |
| `bldc_sensorless_sim.m` | MATLAB script for running the simulation |
| `build_bldc_sensorless_model.m` | MATLAB script for building the Simulink model |
| `EV_BLDC_Sensorless_Drive (1).pptx` | Project presentation |
| `Screenshot ... .png` | Simulation result graphs |

## How to Run

1. Install MATLAB with Simulink (Simscape Electrical is recommended).
2. Clone or download this repository.
3. Open MATLAB and set the repository folder as the Current Folder.
4. Open `bldc_sensorless_drive.slx` in Simulink and press **Run**, or run `bldc_sensorless_sim.m` from the MATLAB command window.
5. View the output in the Scope blocks / generated plots.

## Results

The simulation is evaluated on:

- Motor speed response vs time
- Reference speed vs actual speed
- Battery voltage vs time
- Battery SOC vs time

![Result 1](Screenshot%202026-11-05%20184053.png)
![Result 2](Screenshot%202026-11-05%20184114.png)
![Result 3](Screenshot%202026-11-05%20184922.png)
![Result 4](Screenshot%202026-11-05%20184942.png)
![Result 5](Screenshot%202026-11-05%20184959.png)
![Result 6](Screenshot%202026-11-05%20185019.png)

## Key Features

- No physical speed sensor required
- Stable speed tracking under changing load
- Real-time SOC and voltage monitoring
- Complete design and analysis in MATLAB/Simulink

## Tools Used

- MATLAB
- Simulink

## Conclusion

The proposed sensorless drive with an adaptive controller and battery monitoring gives improved speed control, efficient battery management and reliable operation, making it suitable for electric vehicle applications.
