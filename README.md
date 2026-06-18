# Tergane Robotics Control

This repository contains the control system for the Tergane robotic arm. It includes the low-level embedded firmware for the ESP32 microcontroller and the high-level control scripts developed in MATLAB.

## Repository Structure

- `firmware_esp32/`: Contains the Arduino sketch (`firmware_esp32.ino`) for the ESP32.
- `matlab_closed_loop_controller.m`: A MATLAB script for testing closed-loop step responses of the robot's joints.
- `matlab_trapezoidal_trajectory_controller.m`: A MATLAB script that generates and sends a trapezoidal velocity trajectory to move the robot's joints smoothly to a target position.

## ESP32 Firmware

The ESP32 acts as the low-level hardware interface and control loop processor. Features include:
- **Sensor Reading**: Uses an ADS1115 external ADC to read joint angles accurately as voltages.
- **Motor Control**: Outputs PWM to drive 5 individual motors (Base, Shoulder, Elbow, Wrist, End Effector/Grip).
- **Onboard PID**: Implements a high-frequency (125 Hz) discrete PID controller with anti-windup (back-calculation) and stiction feedforward.
- **Serial Protocol**: Communicates with the host PC via a highly efficient custom binary serial protocol at 500,000 baud. It receives PID tuning parameters and reference targets, and returns high-resolution sensor telemetry and actual control effort (PWM/Volts).

### Setup
1. Open `firmware_esp32/firmware_esp32.ino` in the Arduino IDE.
2. Install necessary libraries: `Adafruit_ADS1X15`.
3. Select your ESP32 board and compile/upload the code.

## MATLAB Controllers

The high-level controller scripts run on a PC and communicate with the ESP32 to dictate reference setpoints and log telemetry. 

### `matlab_closed_loop_controller.m`
- Connects to the ESP32 over serial.
- Sends a discrete absolute position target to observe the step response.
- Logs the position (in degrees) and control effort (in volts) in real-time.
- Automatically compares the hardware response against an expected theoretical model transfer function.

### `matlab_trapezoidal_trajectory_controller.m`
- Operates similarly to the closed-loop script but instead of an instantaneous step, it profiles the movement.
- Computes a smooth trapezoidal trajectory given a specific target and run time.
- Streams real-time setpoints to the ESP32 so the joint follows the trajectory.
- Useful to avoid sudden jumps, mechanical stress, or exceeding actuator limits.

### Usage
1. Make sure the ESP32 is flashed and connected to your computer.
2. Verify the correct COM port (e.g., `COM8`) is set in the MATLAB scripts.
3. Open either MATLAB script, adjust the `USER CONTROLS` (such as `TARGET_JOINT`, `TARGET_DEGREES`, and controller gains) at the top of the file.
4. Run the script to execute the movement and view the generated performance plots.
