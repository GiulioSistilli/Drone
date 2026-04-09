import gymnasium as gym
from gymnasium import spaces
import numpy as np
import mujoco
from pathlib import Path

class DroneHoverEnv(gym.Env):
    def __init__(self, xml_path, target_height=10.0):
        super(DroneHoverEnv, self).__init__()
        self.model = mujoco.MjModel.from_xml_path(xml_path)
        self.data = mujoco.MjData(self.model)
        self.target_height = target_height
        
        self.action_space = spaces.Box(low=-1.0, high=1.0, shape=(4,), dtype=np.float32)
        # Adding 11 dims: [z_error, qx, qy, qz, qw, vx, vy, vz, wx, wy, wz]
        self.observation_space = spaces.Box(low=-np.inf, high=np.inf, shape=(11,), dtype=np.float32)
        
        self.max_steps = 1000
        self.current_step = 0
        self.wind_speed = np.array([0.0, 0.0, 0.0])
        
        # Domain Randomization Base Params
        self.drone_body_id = mujoco.mj_name2id(self.model, mujoco.mjtObj.mjOBJ_BODY, "x2")
        self.base_mass = self.model.body_mass[self.drone_body_id].copy()
        
    def set_wind(self, vx, vy, vz):
        self.wind_speed = np.array([vx, vy, vz])
        if hasattr(self.model.opt, 'wind'):
            self.model.opt.wind[:] = [vx, vy, vz]

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        mujoco.mj_resetData(self.model, self.data)
        
        # --- DOMAIN RANDOMIZATION (Sim2Real Bridge) ---
        # Randomize mass by +/- 10%
        mass_scale = np.random.uniform(0.9, 1.1)
        self.model.body_mass[self.drone_body_id] = self.base_mass * mass_scale
        
        # Randomize motor efficiency profiles
        self.motor_efficiency = np.random.uniform(0.95, 1.05, size=(4,))
        
        qpos_adr = self.model.body_jntadr[self.drone_body_id]
        self.data.qpos[qpos_adr:qpos_adr+3] = [
            np.random.uniform(-1, 1), 
            np.random.uniform(-1, 1), 
            self.target_height + np.random.uniform(-2, 2)
        ]
        
        self.current_step = 0
        mujoco.mj_forward(self.model, self.data)
        return self._get_obs(), {}

    def step(self, action):
        self.current_step += 1
        
        # Apply Motor Randomisation Noise
        scaled_action = ((action + 1.0) / 2.0 * 13.0) * self.motor_efficiency
        self.data.ctrl[:4] = scaled_action
        
        for _ in range(5):
            mujoco.mj_step(self.model, self.data)
            
        obs = self._get_obs()
        z_pos = self.data.qpos[2]
        
        error_z = abs(self.target_height - z_pos)
        error_xy = np.linalg.norm(self.data.qpos[:2])
        wobble_penalty = np.linalg.norm(self.data.qpos[3:7] - np.array([1, 0, 0, 0])) 
        
        reward = 1.0 - (0.5 * error_z) - (0.2 * error_xy) - (0.5 * wobble_penalty)
        terminated = False
        if z_pos < 0.2:
            reward -= 100.0  
            terminated = True
            
        truncated = self.current_step >= self.max_steps
        return obs, reward, terminated, truncated, {}

    def _get_obs(self):
        qpos_adr = self.model.body_jntadr[self.drone_body_id]
        qvel_adr = self.model.jnt_dofadr[qpos_adr]
        
        z_pos = self.data.qpos[qpos_adr + 2]
        z_error = self.target_height - z_pos
        quaternion = self.data.qpos[qpos_adr+3:qpos_adr+7]
        lin_vel = self.data.qvel[qvel_adr:qvel_adr+3]
        ang_vel = self.data.qvel[qvel_adr+3:qvel_adr+6]
        
        obs = np.concatenate([[z_error], quaternion, lin_vel, ang_vel]).astype(np.float32)
        
        # Add Sensor Noise to mask Sim2Real GAP (e.g., GPS wobble)
        noise = np.random.normal(0, 0.05, size=obs.shape)
        return obs + noise
