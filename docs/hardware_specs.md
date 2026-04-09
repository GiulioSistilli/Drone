# Skydio X2 - Hardware Specifications for 3D Printing

This document outlines the physical and mathematical specifications of the drone used in our MuJoCo simulation based on DeepMind's `mujoco_menagerie`. Use this as a reference when acquiring parts and printing the frame for reality integration.

## Dimensional Specifications
- **Type**: Quadcopter (X configuration)
- **Central Mass**: ~1.32 kg
- **Footprint**: Approx 0.4 x 0.4 meters
- **Rotor Spacing**: 4 distinct rotor arm extensions, approximately 0.2m arm lengths.
- **Rotor Disks**: ~0.13m radius

## Required Flight Electronics
To build this, you need more than just the frame. Acquire:
1. **Flight Controller**: Pixhawk 4 / 6C or equivalent running PX4 Autopilot. If using the RL policy physically, an edge-compute board like a Raspberry Pi 4 is needed to compute network tensor inferences at >100Hz and push I2C commands to ESCs.
2. **ESCs (Electronic Speed Controllers)**: 4-in-1 ESC with rapid DShot600 capability for fast RPM adjustments matching our RL frequency.
3. **Motors**: 4x Brushless DC Motors matching the simulated thrust scale (the Skydio X2 uses high-efficiency proprietary motors, look for ~2207 / 2306 stators).
4. **Propellers**: 10" or similar pitch bi-blades.
5. **Sensors required for RL Model**: 
   - IMU (6-DOF gyro & accelerometer) for raw attitude/angular velocity rates.
   - GPS / Optical Flow for world odometry matching the simulation.

## Exporting the Frame for Printing
The raw 3D mesh files for the drone frame and arms are located in the MuJoCo simulation assets folder. 
Search within `mujoco_menagerie` for `skydio_x2/assets/*.obj`. You can drag and drop these `.obj` files into Cura or PrusaSlicer and slice them directly for your printer (PETG or Carbon-Fiber PLA recommended for frame rigidity).
