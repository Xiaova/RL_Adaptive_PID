import gymnasium as gym
from stable_baselines3 import PPO
from stable_baselines3.common.env_checker import check_env
from rl_env import MotorPIDEnv
import os

def train():
    # 1. Create Environment
    try:
        env = MotorPIDEnv()
    except Exception as e:
        print(f"Error connecting to STM32: {e}")
        return

    # 2. Validate Environment
    print("Checking environment...")
    # check_env(env) # Optional: ensures gymnasium compliance

    # 3. Initialize PPO Model
    # MlpPolicy is suitable for vector observations
    model = PPO("MlpPolicy", env, verbose=1, tensorboard_log="./ppo_motor_tensorboard/")

    # 4. Train the model
    print("Starting training...")
    try:
        model.learn(total_timesteps=10000)
        print("Training completed.")
    except KeyboardInterrupt:
        print("Training interrupted by user.")

    # 5. Save the model
    model_path = "ppo_adaptive_pid_model"
    model.save(model_path)
    print(f"Model saved to {model_path}")

    # 6. Close environment
    env.close()

if __name__ == "__main__":
    train()
