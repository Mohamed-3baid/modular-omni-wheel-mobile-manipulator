# Modular Omni-Wheel Mobile Manipulator

![Status](https://img.shields.io/badge/Status-Completed-brightgreen)
![Methodology](https://img.shields.io/badge/Design-VDI%202206%20%7C%20TRIZ-blue)
![Controllers](https://img.shields.io/badge/MCU-Dual%20ESP32--S3%20%7C%20ESP32--CAM-red)
![Simulation](https://img.shields.io/badge/Simulation-MATLAB%20%7C%20Simulink%20%7C%20Simscape-orange)

> **Executive Summary:** A modular, holonomic 4-wheel Mecanum mobile manipulator engineered under the **VDI 2206** mechatronic design methodology for dual-mode (Manual Teleoperation & Autonomous) pick-and-place missions. The system achieves **±4 mm repeatability**, **250 g payload capacity**, and a **12 s pick-and-place cycle time**, backed by isolated power distribution, closed-loop PID motion control, and real-time QR-based vision sorting.

---

## 🎥 System Demonstration

[![Watch the Demo Video](https://img.youtube.com/vi/uzJn1v4SRGo/hqdefault.jpg)](https://youtu.be/uzJn1v4SRGo)

*(Click the thumbnail above to watch the full demonstration video on YouTube)*
![Robot Full Assembly](media/pic_4.jpeg)


---

## 1. System Architecture & Communication

To ensure true modularity and simplify fault isolation, the robot uses a **distributed dual-controller architecture** separating locomotion from manipulation:

* **Mobile Base Node (`ESP32-S3-WROOM-1U-N4R8`):** Executes holonomic Mecanum kinematics, reads 4x wheel encoders (`JGA25-370`) and `MPU6050` IMU data, runs closed-loop PID speed/position control, and drives 4x 12V DC geared motors via dual `L298N` H-bridges.
* **Self-Contained Manipulator Node (`ESP32-S3-WROOM-1U-N4R8`):** Mounted on a dedicated under-arm electronics platform, controlling the robotic arm joints (`MG996R` / `MG90S`) and rack-and-pinion gripper via a `PCA9685` 16-channel 12-bit PWM driver over **I2C**.
* **Vision & Perception Node (`ESP32-CAM`):** Performs real-time QR code detection and target color identification to trigger autonomous placement sequences.
* **Wireless & HMI Layer:** Modules communicate via **ESP-NOW** for low-latency coordination, paired with a wireless remote and a custom **Mecanum Robot Monitor** dashboard displaying live PID error, encoder pulses, X/Y odometry, speed history, and QR readings.

---

## 2. Hardware & Power Stack (55.5 W Total Budget)

| Subsystem | Component | Qty | Function / Specification |
| :--- | :--- | :---: | :--- |
| **Controllers** | ESP32-S3-WROOM-1U-N4R8 | 2 | Distributed Base & Manipulator control |
| **Vision** | ESP32-CAM | 1 | QR code & color target identification |
| **Sensors** | JGA25-370 Encoders & MPU6050 IMU | 4 / 1 | Odometry, velocity feedback, and heading |
| **Drive Actuators** | 12V DC Geared Motors + Mecanum Wheels | 4 | Holonomic motion (X, Y, Yaw) within 50×50 cm |
| **Motor Drivers** | L298N Dual H-Bridge | 2 | PWM speed & direction control |
| **Arm Actuators** | MG996R & MG90S Metal-Gear Servos | 1 / 3 | High-torque joints & rack-and-pinion gripper |
| **Servo Driver** | PCA9685 (16-Ch, 12-bit PWM) | 1 | I2C-controlled servo actuation |
| **Power System** | 12V 4000mAh Li-ion Pack + Dual Buck Converters | 1 / 2 | Isolated rails: 12V→5V (Logic) & 12V→6V (Servos) |
| **Safety** | Main Power Switches & PTC/Main Fuses | 2 / 2 | Hardware emergency shutdown & overcurrent protection |

---

## 3. Modeling, Simulation & Control Strategy

* **Actuator Sizing (Simulink & Simscape Multibody):** Built a full 3D multibody dynamic model of the chassis, Mecanum wheels, arm, and gripper to simulate spatial contact forces, trajectory generation, and peak joint torque/speed requirements before fabrication.
* **Closed-Loop PID Tuning:** Tuned the base velocity/position PID controller in MATLAB/Simulink to eliminate steady-state error and stabilize step response.
* **State-Machine Mission Logic:**
  1. **Manual Mode:** Wireless teleoperation for rapid cube collection.
  2. **Autonomous Mode:** `Read QR Code` → `Determine Target Zone` → `Execute Holonomic Maneuver` → `Arm Positioning & Release`.

---

## 4. Key Engineering Challenges & Design Iterations

| Engineering Challenge | Root Cause & Impact | Implemented Solution |
| :--- | :--- | :--- |
| **ESP32 Brownouts & Resets** | High current spikes from simultaneous servo actuation caused voltage drops on the shared power rail. | Redesigned power distribution with **isolated rails**: dedicated `12V→6V` buck converter + `PCA9685` for servos, separate `12V→5V` rail for ESP32s. |
| **Lack of Arm Modularity** | Initial wiring routed arm electronics inside the mobile base, preventing independent testing. | Designed an under-arm electronics bay housing the arm's dedicated ESP32 and power board for plug-and-play modularity. |
| **Actuator Under-Sizing** | Plastic-geared `SG90` servos stalled and jittered under peak cube loads. | Upgraded to metal-geared `MG90S` and `MG996R` servos based on Simscape torque sizing. |
| **Gripper Slippage** | Small finger contact area caused cubes to slip during lateral Mecanum acceleration. | Redesigned the rack-and-pinion jaws with wider contact geometry and high-friction gripping pads. |

---

## 5. Quantitative Validation & Test Results

| Performance Metric | Measured Value | Design Requirement | Status |
| :--- | :---: | :---: | :---: |
| **Maximum Payload** | 250 g | ≥ 200 g | Pass |
| **Gripper Pickup Success Rate** | 90% (18/20 trials) | ≥ 85% | Pass |
| **Arm Positioning Accuracy** | ±5 mm | ≤ ±10 mm | Pass |
| **System Repeatability (5 Cycles)** | ±4 mm | ≤ ±10 mm | Pass |
| **Pick-and-Place Cycle Time** | 12 s | ≤ 15 s | Pass |
| **Maximum Horizontal Reach** | 280 mm | ≥ 250 mm | Pass |
| **Servo Response Time** | 0.4 s | ≤ 1.0 s | Pass |
| **Object Retention (In Motion)** | 90% | ≥ 85% | Pass |

---

## 6. Repository Structure

```text
modular-omni-wheel-mobile-manipulator/
├── firmware/       # ESP32-S3 (Base & Arm) and ESP32-CAM source code
├── docs/           # Full VDI 2206 Technical Report (PDF), schematics, and CAD drawings
├── media/          # Hardware photos, CAD renders, and HMI screenshots
└── README.md       # Project engineering dossier
