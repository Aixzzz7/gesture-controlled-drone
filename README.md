# Hand-Gesture-Controlled Quadcopter (ESP32 + ESP-NOW)

A custom, low-cost quadcopter controlled by hand and forearm orientation via a wearable wireless controller. Designed, wired, coded, and CAD-modeled from scratch as part of my engineering portfolio.

Demo Video: https://youtu.be/A6qYMXTllEw


## Current Status
- **Working:** ESP-NOW wireless communication between the wearable controller (ESP32) and the drone (ESP32-C3); MPU6050 IMU reading with a custom complementary filter for stable roll/pitch tracking; all 4 brushed motor channels driven via PWM through custom AO3400 MOSFET + flyback diode stages; arming logic and dynamic motor-speed response to both hand tilt and drone tilt.
- **In Progress:** Final power delivery tuning (1S LiPo connector/battery optimization and moving from breadboard/perfboard testing to a permanent flight layout) to achieve stable, sustained hover.

## System Architecture
- **Wearable Controller (Transmitter):** ESP32 DevKit + MPU6050 IMU mounted in a custom 3D-printed forearm enclosure (`controller_box` / `Glove_box` designed in Onshape). Sends target orientation and control commands over **ESP-NOW** for low-latency wireless communication.
- **Flight Controller (Receiver):** ESP32-C3 SuperMini + onboard MPU6050 IMU (I2C @ 100 kHz).
- **Actuation & Power Stage:** 4× 8520 coreless brushed motors with 65 mm propellers, driven by low-side **AO3400 N-channel MOSFETs**, **SS14 Schottky flyback diodes**, 100 kΩ pull-down gate resistors, and 220 µF decoupling capacitors.
- **Mechanical Design:** Custom X-frame (120 mm motor-to-motor) and sensor/controller enclosures modeled in Onshape and printed on a Bambu Lab P1S (0.20 mm Standard PLA).

## Key Engineering Challenges & Debugging
- **Sensor Fusion:** Implemented a complementary filter on the MPU6050 data to combine gyroscope responsiveness with accelerometer stability, preventing drift during quick hand movements.
- **Hardware Debugging:** Diagnosed and resolved reversed flyback diodes that caused unintended motor spin-up, tested individual MOSFET channels via serial PWM debugging, and burned through multiple SMD transistors/diodes while dialing in the power stage.
- **Supply Chain Constraints:** Built around locally available components and custom SMD-to-breadboard adapter soldering due to shipping restrictions on lithium batteries and parts.

## Repository Structure
- `/transmitter_glove/transmitter_glove.ino` — Code for the wearable ESP32 glove/forearm controller (IMU reading, complementary filter, ESP-NOW sender).
- `/receiver_drone/receiver_drone.ino` — Code for the ESP32-C3 drone flight controller (ESP-NOW receiver, arming logic, motor mixing/PWM).


## Planned Next Steps
- Complete final perfboard/PCB migration and tune PID gains for stable flight.
- Add finger-input control to complement forearm tilt.
- Document flight tests and latency benchmarks.
