# ESP32-Based Safety-Aware Quadrotor Platform

> A reproducible ESP32-based quadrotor platform for embedded flight control, safety experiments, and teaching.

## :airplane: Overview

This repository contains the source code, test photos, and test videos for an ESP32-based quadrotor platform.

The platform includes:

- `ESP32` flight controller firmware
- `ESP32` handheld remote controller firmware
- attitude, altitude, and position-related control modules
- safety logic, telemetry, tuning, and debugging support
- hardware test photos and flight test videos

## :sparkles: Features

- `MPU6050` attitude sensing
- `BMP388 / BMP3XX` barometric altitude estimation
- `MTF-02P` optical flow and range sensor support
- `ESP-NOW` and `Wi-Fi + UDP` communication modes
- `ArduinoOTA` and `WebSerial` debugging workflow
- FreeRTOS multi-task execution on ESP32
- startup safety check and link-loss protection
- PID tuning and blackbox-style runtime diagnostics

## :file_folder: Repository Structure

```text
.
|-- README.md
|-- firmware/
|   |-- drone/
|   |   |-- axis-4.ino
|   |   |-- CommSystem.ino
|   |   |-- DroneConfig.h
|   |   |-- MotorControl.ino
|   |   |-- PidControl.ino
|   |   |-- SensorsIMU.ino
|   |   `-- SystemTools.ino
|   `-- remote/
|       `-- remoter.ino
|-- docs/
|   `-- images/
`-- media/
    `-- videos/
```

## :jigsaw: Project Architecture

### 1. Drone firmware

Main path: `firmware/drone/`

- `axis-4.ino`
  - system bootstrap
  - communication-mode initialization
  - task creation and main runtime flow
- `DroneConfig.h`
  - GPIO mapping
  - packet structures
  - runtime state and parameter definitions
- `CommSystem.ino`
  - `ESP-NOW` / `Wi-Fi UDP` packet handling
  - telemetry and parameter synchronization
  - OTA mode entry and LED status control
- `PidControl.ino`
  - attitude PID
  - position-hold PID
  - PID limiting and reset logic
- `MotorControl.ino`
  - motor mixing
  - PWM conversion
  - altitude compensation
- `SensorsIMU.ino`
  - MPU6050, BMP388, and MTF-02P integration
- `SystemTools.ino`
  - diagnostics
  - voltage compensation
  - debug output
  - blackbox helper functions

### 2. Remote firmware

Main path: `firmware/remote/`

- `remoter.ino`
  - joystick input reading
  - ST7735 screen display
  - drone link status and telemetry display
  - PID parameter editing and synchronization
  - `ESP-NOW` / `Wi-Fi UDP` control transmission

### 3. Communication modes

- `ESP-NOW`
  - direct low-latency peer-to-peer control
- `Wi-Fi + UDP`
  - the drone creates an AP
  - the remote communicates through UDP
  - useful for development and OTA-related workflows

### 4. Control pipeline

1. The remote sends throttle, yaw, pitch, and roll commands.
2. The drone receives commands by `ESP-NOW` or `UDP`.
3. The IMU task estimates attitude.
4. PID computes pitch, roll, and yaw corrections.
5. Altitude and optional position-hold compensation are applied.
6. Motor mixing produces `M1` to `M4` outputs.
7. Telemetry and state are returned to the remote.

## :wrench: Hardware Summary

Based on the source code, the main hardware blocks are:

- ESP32 flight controller
- 4 ESCs and 4 motors
- MPU6050 IMU
- BMP388 or compatible BMP3XX barometer
- MTF-02P optical flow / range sensor
- ESP32 remote controller
- joystick inputs
- ST7735 display
- 3S / 4S battery support

Important pin examples from `firmware/drone/DroneConfig.h`:

- motors: `GPIO 18`, `19`, `4`, `5`
- MPU6050 interrupt: `GPIO 23`
- barometer I2C: `GPIO 32`, `33`
- MTF-02P UART: `GPIO 16`, `17`

## :hammer_and_wrench: Software Requirements

Recommended environment:

- Arduino IDE 2.x or PlatformIO
- ESP32 Arduino core

Referenced libraries include:

- `WiFi`
- `esp_now`
- `Preferences`
- `ArduinoOTA`
- `ESPAsyncWebServer`
- `WebSerial`
- `Adafruit_BMP3XX`
- `Adafruit_GFX`
- `Adafruit_ST7735`
- `I2Cdev`
- `MPU6050_6Axis_MotionApps20`

## :rocket: Build and Flash

### Drone firmware

1. Open `firmware/drone/axis-4.ino` as the main Arduino sketch.
2. Ensure all other drone `.ino` files and `DroneConfig.h` remain in the same sketch folder.
3. Install the required libraries.
4. Select the correct ESP32 board and COM port.
5. Review hardware settings and pin assignments in `firmware/drone/DroneConfig.h`.
6. Build and upload to the flight-controller ESP32.

### Remote firmware

1. Open `firmware/remote/remoter.ino` as the remote-controller sketch.
2. Install the required ESP32 and display libraries.
3. Select the correct ESP32 board and COM port.
4. Build and upload to the remote controller.

## :clipboard: Operation Steps

### A. Drone startup

1. Power the flight controller and connected sensors.
2. Keep the drone level and stationary during initialization.
3. Wait for IMU initialization and startup safety checks to complete.
4. Confirm the communication mode:
   - `ESP-NOW`
   - `Wi-Fi AP + UDP`
5. Wait until the drone reports ready status.

### B. Remote startup

1. Power the remote controller.
2. Verify joystick and display behavior.
3. Wait for the remote to pair or receive telemetry.
4. Check battery, link, and arm status on screen.

### C. Arming and test flight

1. Make sure throttle is at minimum.
2. Confirm propellers, frame, and wiring are secure.
3. Use the configured arming gesture from the remote.
4. Increase throttle gradually after arm confirmation.
5. Perform first tests in a safe open area.

### D. Tuning workflow

1. Inspect the current PID values on the remote.
2. Adjust pitch, roll, yaw, offsets, and supporting parameters carefully.
3. Save parameters only while disarmed.
4. Re-test one change at a time.

### E. Debug / OTA workflow

The code includes support for:

- `ArduinoOTA`
- `WebSerial`
- Wi-Fi-based debugging

Before publishing the project, replace credentials and review network security settings.

## :camera: Test Media

- hardware photos are stored in `docs/images/`
- flight test videos are stored in `media/videos/`

## :warning: Notes and Precautions

### 1. Safety first

This code drives real motors and propellers. Always:

- remove propellers during initial flashing and bench tests
- verify motor order and direction
- test arming and disarming before free flight
- verify battery voltage sensing
- test communication-loss behavior in a controlled environment

### 2. Replace credentials before making the repo public

The firmware contains hard-coded Wi-Fi names, passwords, and device identifiers for development. Replace them with safe placeholders before public release.

### 3. Sensor-dependent features

Altitude hold and position-hold support depend on the actual hardware present:

- missing barometer: altitude features may degrade or be disabled
- missing MTF-02P: position hold and laser-assisted altitude control may be unavailable

## :outbox_tray: Upload to GitHub

Basic upload flow:

```bash
git init
git add .
git commit -m "Initial commit"
git branch -M main
git remote add origin <your-repo-url>
git push -u origin main
```
