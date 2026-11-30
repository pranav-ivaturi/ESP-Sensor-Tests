# ICM-42688-P IMU Test

## Overview
This project interfaces the **ICM-42688-P 6-axis IMU** with an ESP32 using the I²C communication protocol. It reads accelerometer, gyroscope, and temperature data, calculates the average of 100 samples, and displays the results on the Serial Monitor.

## Hardware Requirements
- ESP32-WROOM-32 Development Board
- ICM-42688-P 6-axis IMU module
- Jumper wires
- USB cable for programming and serial communication

## Wiring Diagram

### ESP32 to ICM-42688-P (I²C)

| ESP32 Pin | ICM-42688-P Pin |
|---|---|
| 3.3V | VCC |
| GND | GND |
| GPIO 21 | SDA |
| GPIO 22 | SCL |

**I²C Configuration**
- SDA: GPIO 21
- SCL: GPIO 22
- I²C Address: `0x68`
- Communication Speed: 400 kHz

**Note:** Ensure that the IMU module is powered using 3.3V and that both devices share a common ground.

## Sensor Specifications

| Parameter | Configuration |
|---|---|
| Accelerometer Range | ±16 g |
| Gyroscope Range | ±2000 °/s |
| Sampling Rate | 1 kHz |
| Communication Protocol | I²C |
| Accelerometer Output | X, Y, Z (g) |
| Gyroscope Output | X, Y, Z (°/s) |
| Temperature Output | °C |

## Software Requirements
- Arduino IDE
- ESP32 board package
- Wire.h library (included with Arduino IDE)

The current `main/main.c` contains Arduino C++ (`Wire`, `Serial`, `setup`, and `loop`), although the surrounding project uses ESP-IDF and names the file `.c`. It cannot be built as a normal ESP-IDF C source in its current form. To use Arduino IDE, copy the code into an Arduino `.ino` sketch; otherwise the project needs an Arduino-as-component setup and C++ source configuration.

## Working Principle

1. Initializes I²C communication between the ESP32 and the IMU.
2. Reads the `WHO_AM_I` register to verify the sensor identity (`0x47`).
3. Enables the accelerometer and gyroscope.
4. Configures both sensors for ±16 g and ±2000 °/s operation.
5. Collects 100 samples of accelerometer, gyroscope, and temperature data.
6. Calculates the average values of all measurements.
7. Prints the results to the Serial Monitor at 115200 baud.
8. Waits one second after each measurement cycle; sampling itself also takes at least one second.

## Output

The Serial Monitor displays:

- **Accelerometer:** X, Y, Z acceleration in g
- **Gyroscope:** X, Y, Z angular velocity in °/s
- **Temperature:** Sensor temperature in °C

All measurements are displayed with four decimal places for motion data and two decimal places for temperature.

## How to Run

1. Connect the ICM-42688-P to the ESP32 according to the wiring table.
2. Open the code in Arduino IDE.
3. Select the appropriate ESP32 board and COM port.
4. Upload the program.
5. Open Serial Monitor.
6. Set the baud rate to **115200**.
7. Observe the averaged sensor readings.

## Applications
- Inertial measurement and motion tracking
- Angular velocity measurement
- Orientation and tilt sensing
- Robotics and embedded systems
- Sensor testing and calibration
- ESP32-based data acquisition systems

## Notes
- Keep the IMU stationary during initial testing to observe stable readings.
- Accelerometer readings may show approximately 1 g along the axis aligned with gravity.
- Gyroscope readings should be close to 0 °/s when stationary, subject to sensor bias.
- The output is averaged over 100 samples to reduce measurement noise.
- This project is intended for sensor testing and data acquisition.

