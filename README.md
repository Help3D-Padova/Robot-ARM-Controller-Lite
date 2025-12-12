# HELP3D Robot Arm Controller – LITE (UNO, 3 Axis)

## Overview
HELP3D Robot Arm Controller is an open-source experimental controller for a multi-axis robotic arm, designed for stepper-driven joints and inspired by CNC and industrial robot controllers.

This LITE version targets:
- Arduino UNO
- 3 axes (J1, J2, J3)
- Stepper motors with external drivers
- Open-loop control (no encoders, no endstops)

The project includes:
- Custom Arduino firmware
- Python GUI
- Motion planning with blending and acceleration profiles

This branch is intended as a stable experimental base before the MEGA / PRO version.

---
<img width="990" height="752" alt="image" src="https://github.com/user-attachments/assets/51980ab8-834b-4361-91a3-9631af7cda22" />

## Features

### Motion
- Absolute joint moves (JMOVE)
- Relative joint moves (JREL)
- Configurable max speed and acceleration
- Motion profiles:
  - TRAP
  - SOFT
  - SILK
- SmoothK parameter
- Segment blending

Note: In this LITE version blending may cause the robot not to reach the exact target position. This will be fixed in the PRO version.

---

### Teach Mode
- JOG inside Teach tab
- Save waypoints from real robot position
- Waypoints include joint positions and feed rate
- Teach points saved only when robot is IDLE

---

### Configuration
- Joint limits
- Steps per degree
- Direction inversion
- Motion parameters
- Gripper angles
- EEPROM save/load

---

### Safety
- Emergency stop (M112)
- Software joint limits
- ESTOP recovery (M999)

---

## Hardware Requirements

### Controller
- Arduino UNO
- External stepper drivers
- 3 stepper motors
- Optional gripper servo

### Default Pin Mapping (UNO)

| Axis | STEP | DIR | EN |
|------|------|-----|----|
| J1   | D2   | D3  | D4 |
| J2   | D5   | D6  | D7 |
| J3   | D8   | D9  | D10 |

Gripper servo: D11

---
<img width="987" height="751" alt="image" src="https://github.com/user-attachments/assets/b5ddcf59-c25b-47ae-9b76-8b550ed3a0ca" />

## Software Requirements

### Arduino
- Arduino IDE
- Libraries:
  - AccelStepper
  - Servo

### PC (GUI)
- Python 3.9+
- Dependencies:


---

## Installation

### Firmware
1. Open the .ino file in Arduino IDE
2. Select Arduino UNO
3. Install required libraries
4. Upload firmware

### GUI

---

## Known Limitations
- No endstops
- No encoders
- No absolute homing
- Blending may skip final target
- 3 axes only

---

## License
MIT License

---

## Disclaimer
This project is for experimental and educational use only. Robotic arms can be dangerous. Always test at low speed and without load.
<img width="976" height="754" alt="image" src="https://github.com/user-attachments/assets/7fe49858-c19f-4867-af26-98fc74a24555" />
