# ErgCurve | ME 100  | UC Berkeley

**A three node wireless rowing feedback system designed to help rowers improve their technique and develop more consistent strokes.**

---

## Overview

ErgCurve is a three node wireless rowing feedback system designed to help rowers improve their technique and develop more consistent strokes.

The system tracks handle force, handle movement, and seat position. It analyzes each rowing stroke against an ideal force curve and provides real time feedback to help identify technique errors.

## Features

- Measures handle force and movement.
- Tracks seat position during each stroke.
- Compares measured force curves against an ideal rowing curve.
- Generates a performance score for each stroke.
- Provides real time feedback through an LCD, servo gauge, LEDs, and buzzer.
- Detects two common rowing technique errors:
  - **Shooting the Slide:** Seat moves before the handle pull begins.
  - **Early Force Drop:** Handle force decreases too early during the drive phase.

## System Architecture

ErgCurve consists of three ESP32 based nodes that communicate wirelessly using ESP NOW.

| Node | Function | Components |
|---|---|---|
| **Node 1 – Handle Sensor** | Measures handle force and movement | ESP32, Load Cell, HX711, IMU |
| **Node 2 – Seat Sensor** | Tracks seat position | ESP32, Ultrasonic Sensor, OLED |
| **Node 3 – Feedback System** | Analyzes strokes and provides feedback | ESP32, LCD, Servo, LEDs, Buzzer |

### Node Descriptions

- **Node 1 – Handle Sensor:** Measures handle force and movement.
- **Node 2 – Seat Sensor:** Tracks seat position throughout the rowing stroke.
- **Node 3 – Feedback System:** Processes sensor data, analyzes strokes, and provides feedback.

## Hardware

| Quantity | Component |
|---|---|
| 3 | ESP32-S3 TFT Feather |
| 1 | 200 kg S-Type Load Cell |
| 1 | HX711 Load Cell Amplifier |
| 1 | MPU-9250/6500/9255 IMU |
| 1 | HC-SR04 Ultrasonic Sensor |
| 1 | SSD1306 OLED Display |
| 1 | Green and Red LEDs |
| 1 | Piezo Buzzer |
| 1 | Servo Motor |
| 1 | 3.7V LiPo Battery |
| 1 | External Power Source |

## Software & Tools

- MicroPython
- ESP-NOW Wireless Communication
- Thonny IDE
- Supporting Python Libraries

## How It Works

1. **Node 1** collects handle force and movement data.
2. **Node 2** measures seat position throughout the stroke.
3. Nodes 1 and 2 transmit sensor data wirelessly to Node 3.
4. **Node 3** processes the data and compares the measured force curve against an ideal curve.
5. The system calculates a performance score and provides feedback through the display, servo, LEDs, and buzzer.

## Setup & Installation

1. Install [Thonny IDE](https://thonny.org/).
2. Install MicroPython firmware on the ESP32 boards.
3. Upload the corresponding code to each node.
4. Connect the sensors and feedback components.
5. Power the nodes and run the system.

Refer to the individual node


## Demo
[Watch the ErgCurve Project Demonstration.](https://youtu.be/JJRdqBhPiWY?si=9745XBZ12DXyj_0f)

## Team
- Sarah Elnahs 
- Estrella Martin Venegas
- Maile Nelson

## Acknowledgments
Developed as part of the ME 100 course at the University of California, Berkeley.