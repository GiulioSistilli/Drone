import os
from stable_baselines3 import PPO
from drone_env import DroneHoverEnv

# Beaufort Scale approximations in m/s
BEAUFORT_SCALE = {
    0: 0.0,   # Calm
    1: 1.0,   # Light air
    2: 2.5,   # Light breeze
    3: 4.5,   # Gentle breeze
    4: 6.5,   # Moderate breeze
    5: 9.0,   # Fresh breeze
    6: 12.0,  # Strong breeze
    7: 15.5,  # Near gale
    8: 19.0,  # Gale
}

def evaluate_curriculum(model, env, episodes=10):
    successes = 0
    for _ in range(episodes):
        obs, _ = env.reset()
        done = False
        survived = True
        while not done:
            action, _states = model.predict(obs, deterministic=True)
            obs, reward, terminated, truncated, info = env.step(action)
            # If terminated before max steps, it crashed
            if terminated:
                survived = False
            done = terminated or truncated
        if survived:
            successes += 1
    return successes / episodes

def main():
    # Attempt to locate the scene.xml file relative to current workspace
    base_path = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    xml_path = os.path.join(base_path, 'src', 'field_inspector', 'models', 'skydio_x2', 'scene.xml')
    
    if not os.path.exists(xml_path):
        print(f"ERROR: Cannot find model at {xml_path}.")
        print("Please ensure you are running this from the workspace root or the model is downloaded.")
        return

    env = DroneHoverEnv(xml_path=xml_path)
    
    print("=== STARTING PPO BEAUFORT SCALE CURRICULUM ===")
    
    # Initialize PPO Model
    model = PPO("MlpPolicy", env, verbose=1)
    
    current_beaufort = 0
    max_beaufort = 8
    
    while current_beaufort <= max_beaufort:
        wind_speed = BEAUFORT_SCALE[current_beaufort]
        print(f"\n[CURRICULUM] Phase {current_beaufort}: Beaufort {current_beaufort} -> Wind: {wind_speed} m/s")
        
        # Apply the current wind condition to the environment
        # We assume wind comes heavily from the X direction with minor perturbations
        env.set_wind(vx=wind_speed, vy=wind_speed*0.1, vz=0.0)
        
        # Train for a set number of timesteps in this wind condition
        model.learn(total_timesteps=50000, reset_num_timesteps=False)
        
        # Evaluate model stability in this wind
        print(f"Evaluating stability under Beaufort {current_beaufort} wind...")
        survival_rate = evaluate_curriculum(model, env)
        
        print(f"Survival Rate: {survival_rate * 100}%")
        
        if survival_rate >= 0.8:
            print("Curriculum stage passed. Upgrading wind difficulty.")
            current_beaufort += 1
            model.save(f"drone_ppo_beaufort_{current_beaufort-1}")
        else:
            print("Curriculum stage failed. AI needs more training in current wind conditions.")
            # It will loop and train again on the same beaufort scale

if __name__ == "__main__":
    main()
