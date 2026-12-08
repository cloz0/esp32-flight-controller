# ESP32 Flight Controller

An ESP32-based flight controller for RC model aircraft.

The primary goal is to develop a modular flight stabilization system featuring manual and assisted flight modes.

## Flight Modes

### Manual Mode
- Direct control through the RC transmitter.
- Automatic stabilization is disabled.
- The pilot maintains full control of the aircraft.

### Assisted Mode (Auto-Leveling)
- RC stick inputs are translated into target roll and pitch angles.
- PID-based control is used for flight stabilization.
- Smooth setpoint transitions help prevent abrupt control responses.
- When the sticks return to neutral, the target attitude returns to level flight (0° roll and pitch).
- The controller attempts to automatically restore the aircraft to a level attitude.

## Hardware

- ESP32 DevKit V1
- MPU6050 (Gyroscope and Accelerometer)
- BMP280 (Barometric Pressure Sensor)
- PCA9685 (PWM Servo Driver)
- RC Receiver
- Brushless ESC and Motor
- 3S LiPo Battery

## Development Goals

- Sensor data acquisition
- Attitude estimation and sensor fusion
- Complementary Filter implementation
- PID controller development and tuning
- Manual and assisted flight modes
- Servo control
- RC signal monitoring and failsafe
- Barometric altitude measurement
- Telemetry

## Development Environment

- PlatformIO
- Arduino Framework
- C++

**Project Status:** Under Development