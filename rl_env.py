import gymnasium as gym
from gymnasium import spaces
import numpy as np
import serial
import time
import serial.tools.list_ports

class MotorPIDEnv(gym.Env):
    """
    Custom Environment for Motor PID Tuning via STM32 Serial
    """
    metadata = {"render_modes": ["human"]}

    def __init__(self, port=None, baudrate=115200):
        super(MotorPIDEnv, self).__init__()

        # Action space: [Kp, Ki, Kd] for Speed PID. Range [0, 500]
        self.action_space = spaces.Box(low=0, high=500, shape=(3,), dtype=np.float32)

        # Observation space: [TargetPosition, ActualPosition, TargetSpeed, ActualSpeed, PWMOut]
        # Normalized or raw depends on preference; here we use raw with loose bounds
        self.observation_space = spaces.Box(
            low=np.array([-5000, -5000, -100, -100, -100]),
            high=np.array([5000, 5000, 100, 100, 100]),
            dtype=np.float32
        )

        if port is None:
            port = self._find_stm32_port()
        
        self.ser = serial.Serial(port, baudrate, timeout=0.5)
        time.sleep(2) # Wait for connection
        
        self.target_position = 720.0 # Default in main.c

    def _find_stm32_port(self):
        ports = list(serial.tools.list_ports.comports())
        for p in ports:
            if any(k in p.description.upper() for k in ["USB", "CH340", "SERIAL", "STM"]):
                return p.device
        raise Exception("STM32 Port not found")

    def _send_cmd(self, cmd):
        self.ser.write(f"@{cmd}\n".encode('utf-8'))
        # Clear buffer if needed, but we expect specific ACKs or Data
        
    def _get_state(self):
        self._send_cmd("GET")
        line = self.ser.readline().decode('utf-8', errors='ignore').strip()
        if line.startswith("$"):
            # Format: $TargetPosition,ActualPosition,TargetSpeed,ActualSpeed,PWMOut,MotorState
            parts = line[1:].split(',')
            if len(parts) == 6:
                return [float(p) for p in parts]
        return None

    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        
        self._send_cmd("RESET")
        time.sleep(0.1)
        self._send_cmd("START")
        time.sleep(0.1)
        
        state_raw = self._get_state()
        if state_raw is None:
            # Retry once
            state_raw = self._get_state() or [0, 0, 0, 0, 0, 0]
            
        observation = np.array(state_raw[:5], dtype=np.float32)
        info = {}
        return observation, info

    def step(self, action):
        # action is [Kp, Ki, Kd]
        kp, ki, kd = action
        self._send_cmd(f"S_P{kp:.2f}I{ki:.2f}D{kd:.2f}")
        
        # Short delay for motor response
        time.sleep(0.05)
        
        state_raw = self._get_state()
        if state_raw is None:
            state_raw = [0, 0, 0, 0, 0, 0] # Fallback
            
        observation = np.array(state_raw[:5], dtype=np.float32)
        motor_state = int(state_raw[5])
        
        # Reward function: minimize tracking error
        pos_error = abs(state_raw[0] - state_raw[1])
        speed_error = abs(state_raw[2] - state_raw[3])
        
        reward = -(0.1 * pos_error + 1.0 * speed_error)
        
        # Penalty for high PWM if needed
        # reward -= 0.01 * abs(state_raw[4])

        terminated = (motor_state == 2) # MOTOR_ARRIVED
        truncated = False
        
        info = {"motor_state": motor_state}
        
        return observation, reward, terminated, truncated, info

    def close(self):
        if self.ser.is_open:
            self.ser.close()
