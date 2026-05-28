# Project: RL-Adaptive PID Motor Control

This project aims to implement an RL-based adaptive PID control system for a motor using an STM32 microcontroller and a Python-based reinforcement learning agent.

## Core Mandates

### Environment & Workflow
- **Conda Environment:** All Python scripts MUST be executed within the `ml` conda environment.
- **Execution:** When running Python scripts via `run_shell_command`, always use `conda run -n ml python <script_path>` to ensure the correct environment is used.

### Technical Context
- **Hardware:** STM32F103C8 microcontroller.
- **Firmware:** Keil uVision project. The core logic is in `User/main.c`, `User/PID.c`, and `User/PID.h`.
- **Control Strategy:** Dual-loop PID (Position outer loop, Speed inner loop).
- **RL Goal:** The RL agent (Python side) should adapt the PID parameters (specifically the Speed PID) in real-time or periodically to optimize motor performance (e.g., minimize overshoot, settling time).

### Communication Protocol
- **Serial Port:** 115200 baud, 8N1.
- **Python to STM32 Commands:**
  - `@S_P<float>I<float>D<float>\n`: Update Speed PID tunings (e.g., `@S_P10.5I0.2D0.1`).
  - `@RESET\n`: Reset the motor state and position.
  - `@START\n`: Start motor movement to the target position.
- **STM32 to Python Telemetry:**
  - `ACK: <message>\r\n`: Acknowledge command reception.
  - `$<TargetPosition>,<ActualPosition>,<TargetSpeed>,<ActualSpeed>,<PWMOut>\r\n`: Periodic telemetry data (comma-separated floats).

## Guidelines for Coding Agent
- **Surgical Edits:** Maintain the existing serial protocol unless a change is explicitly requested.
- **Validation:** Always verify communication functionality after modifying Python or firmware code.
- **Testing:** Use `test_comm.py` as a base for developing more advanced RL training scripts.
