# Autonomous Drone Field Inspector 🚁

This project is a complete end-to-end simulation, Reinforcement Learning, and Sim-to-Real architecture for deploying an autonomous multi-rotor drone capable of navigating and visually inspecting a massive 24-hectare field. Emulated physics strictly mirror the Skydio X2 chassis.

## Project Structure
- `src/field_inspector/`: The ROS 2 packages hosting the autonomous state machine and the MuJoCo bridge.
- `docs/`: Physical integration hardware specifications and the industrial-grade Bill of Materials (BOM) for field assembly.
- `rl_training/`: The Reinforcement Learning (PPO) pipeline to train autonomous flight stability against hurricane-force wings.

## 1. Running the ROS 2 Simulation (Mission Planner)
This node handles the rigid geometric mission. It waits briefly on a schedule before taking off, mapping a 24-hectare grid (240k sq meters) via a lawnmower pattern, streaming live video, and finally returning to home (RTH) vectors for landing. It also contains **Sim2Real bridges**, dynamically outputting noisy RTK GPS coordinates and listening for an emergency RC Radio Override (`/drone/rc_override`).

**Prerequisites**:
- ROS 2 Jazzy, MuJoCo `mujoco_menagerie` (Skydio X2 models)

**Simulation Launch**:
```bash
colcon build
source install/setup.bash
ros2 launch field_inspector simulation_launch.py
```
*To view the attached downward-facing inspection camera during flight, run: `ros2 run rqt_image_view rqt_image_view`*

## 2. Reinforcement Learning & Sim2Real (Neural Network Controller)
Instead of relying strictly on geometry, our `drone_env.py` (Gymnasium) injects Domain Randomization (+/- 10% mass, variable motor latencies) into the drone. We train a Neural Network Policy to maintain perfectly stabilized hovers using `stable-baselines3`. The custom curriculum enforces the severity of winds via the Beaufort scale (Testing upwards to 19 m/s Gales!).

**Starting the Artificial Intelligence Training Pipeline**:
```bash
# Ensure dependencies are installed
pip install -U stable-baselines3 gymnasium mujoco

# Launch the Beaufort wind curriculum!
python3 rl_training/train_curriculum.py
```
