# AI Face-Tracking Fan

**National Central University | Embedded System Design – Final Project**

![System architecture of the ESP32-S3 AI face-tracking fan](architecture.png)

## Overview

This project implements an intelligent face-tracking fan using an ESP32-S3 microcontroller, a camera, two servo motors, and a DC fan. The system detects human faces locally, calculates their position relative to the image center, and adjusts the pan and tilt angles to direct airflow toward the user.

A Wi-Fi web interface provides camera monitoring, face detection results, position errors, inference time, servo angle commands, and fan control status.

## Features

- On-device two-stage AI face detection using MSR01 and MNP01.
- Real-time camera monitoring with a face bounding box and position error.
- Automatic pan and tilt tracking using two SG90 servo motors.
- Automatic fan control based on confirmed face detection.
- Fan shutoff approximately three seconds after the last confirmed detection.
- Dead-zone control, servo angle limits, and consecutive-frame confirmation.
- Fan request cancellation when tracking is disabled or Wi-Fi disconnects.

## Hardware

| Component | Quantity | Purpose |
|---|---:|---|
| ESP32-S3-CAM GOOUUU V1.5 / N16R8 | 1 | Main controller and AI inference |
| Camera module | 1 | Image acquisition |
| SG90 servo motor | 2 | Pan and tilt control |
| Two-axis gimbal | 1 | Mechanical tracking platform |
| L9110 motor driver | 1 | DC fan on/off control |
| DC fan | 1 | Airflow |
| External power supply and wires | As required | Power and connections |

### GPIO Configuration

| Function | ESP32-S3 GPIO |
|---|---|
| Pan servo | GPIO 1 |
| Tilt servo | GPIO 2 |
| L9110 INA | GPIO 14 |
| L9110 INB | GPIO 21 |
| Camera XCLK | GPIO 15 |

Refer to `initCamera()` in the source code for the remaining camera pins. Use an appropriately rated power supply for the motors and fan, and connect the external supply ground to the ESP32-S3 ground.

## Development Environment

- Arduino IDE
- Arduino ESP32 Core 3.0.7 (project version)
- ESP32-S3 with OPI PSRAM enabled
- 2.4 GHz Wi-Fi
- RGB565 camera frames at 320 × 240 (QVGA)
- Compatible face detection components providing `human_face_detect_msr01.hpp` and `human_face_detect_mnp01.hpp`

If the face detection headers are missing, check the installed ESP32 core and compatible face detection libraries.

## Getting Started

1. Download `FaceTrackingFan.ino` into an Arduino sketch folder named `FaceTrackingFan`.
2. Open it in the Arduino IDE, select the appropriate ESP32-S3 board, and enable OPI PSRAM.
3. Configure the Wi-Fi credentials locally:

   ```cpp
   const char *ssid = "YOUR_WIFI";
   const char *password = "YOUR_PASSWORD";
   ```

   Do not commit real Wi-Fi credentials to GitHub.

4. Connect the hardware, verify the mechanical travel limits and motor directions, and upload the sketch.
5. Open the Serial Monitor at 115200 baud and find the assigned IP address.
6. Open that IP address in a browser connected to the same accessible local network.
7. Start face detection, then enable tracking and fan control when required.
8. Stop tracking when finished.

## Tracking Control Parameters

| Parameter | Value |
|---|---|
| Initial pan angle | 90° |
| Initial tilt angle | 145° |
| Provisional pan limits | 40°–140° |
| Provisional tilt limits | 120°–170° |
| Position dead zone | 15 pixels |
| Proportional gain | 0.04°/pixel |
| Maximum angle correction per update | 2° |
| Minimum servo update interval | 120 ms |
| Face confirmation | 2 consecutive frames |
| Fan hold time | 3000 ms |
| Servo PWM frequency | 50 Hz |

The angles are commanded values, not measured physical angles. Verify limits on the actual gimbal before operation. If an axis moves in the wrong direction, adjust `PAN_DIR` or `TILT_DIR`.

## HTTP API

| Method | Endpoint | Description |
|---|---|---|
| GET | `/` | Web control interface |
| GET | `/frame?track=0` | Capture and detect without tracking |
| GET | `/frame?track=1` | Capture, detect, and enable tracking |
| POST | `/off` | Clear the fan request and reset face confirmation |

Each frame is returned as JPEG with detection and control metadata in the `X-Detection` response header. Detection is driven by browser frame requests, rather than an autonomous background service. The web interface does not implement authentication; use it only on a trusted local network.

## Demo Video

[Watch the AI Face-Tracking Fan Demo on YouTube](https://www.youtube.com/watch?v=nMJbtJZQOxU)

## System Design Methodology

The project documentation applies the MIAT methodology with LLM assistance, including hierarchical IDEF0 functional models, GRAFCET discrete-event models, and controller/datapath mapping. It compares the MIAT-assisted design documentation with a pure LLM-generated report.

## Author

**李鎮華**  
National Central University  
Embedded System Design – Final Project
