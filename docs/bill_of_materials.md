# Skydio X2 Replica - Industrial Bill of Materials (BOM)

This is the component shopping list required to assemble physical hardware bridging our sim-to-real gap, tailored for industrial 24-hectare flight endurance.

## 1. Frame & Mechanical
- **Drone Chassis**: 3D Printed Frame using PETG-CF (Carbon Fiber PETG) for high stiffness-to-weight ratio. Use the meshes exported from MuJoCo `skydio_x2/assets/`.
- **Fasteners**: M3 & M2 titanium screw assortments.

## 2. Drive-train
We need efficient cruising propulsion for traversing 24 hectares.
- **Motors**: 4x T-Motor F90 1300KV Brushless Motors (high efficiency torque for 10" props carrying a payload).
- **ESCs**: Hobbywing Xrotor Micro 60A 4-in-1 ESC (DShot 600 capable for split-second RL thrust updates).
- **Propellers**: 10x4.5 APC or Gemfan Bi-blades.

## 3. Avionics & "Brain"
- **Flight Controller**: Pixhawk 6C Min. This handles low-level gyroscopic stabilization and emergency cutoffs.
- **Companion Edge Computer**: Nvidia Jetson Orin Nano. This replaces the Raspberry Pi; it is strictly necessary to run the ROS 2 autonomous pattern, the heavy Reinforcement Learning Neural Network policy, and image processing at 30+ FPS.

## 4. Visual & RTK Navigation Sensors
- **RTK GPS Module**: Holybro H-RTK F9P system. Crucial. Standard GPS drifts by ~3 meters which will crash our lawnmower grid. RTK gives centimeter-level locking.
- **Inspection Camera Payload**: Intel RealSense D455 Depth Camera. Streams RGB visuals and acts as Visual Inertial Odometry (VIO) if GPS enters a deadzone.

## 5. Power & Safety
- **Battery**: 6S 4000mAh Li-Po or Li-Ion pack. Provide 15-20 minutes of flight time.
- **RC Radio Override**: Radiomaster TX16S with TBS Crossfire Micro TX. Absolute highest priority safety tether. Automatically overrides the AI if human pilot intervenes.

**Total Estimated Hardware Cost**: ~$1,500 - $1,800.
