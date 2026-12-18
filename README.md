# ESP32 Flight Controller

An ESP32-WROOM-32D / ESP32 DevKit V1 based flight-controller project for a fixed-wing RC aircraft.

The project is being developed incrementally. Hardware is tested first, then verified modules will be integrated into the flight-control software.

## Current Status

### Working and verified

- PlatformIO project using the Arduino framework.
- ESP32 I2C bus on GPIO21 (SDA) and GPIO22 (SCL).
- PCA9685 detected at I2C address `0x40`.
- MPU6050 detected at I2C address `0x68`.
- BMP280 detected at I2C address `0x76`.
- FS-iA6B iBUS data received through ESP32 GPIO16 / UART2.
- iBUS channel values are displayed on the serial monitor.
- PCA9685 servo outputs are working.
- Manual iBUS control has been tested for:
  - CH1 -> PCA9685 channel 0: aileron Y-cable
  - CH2 -> PCA9685 channel 1: elevator
  - CH4 -> PCA9685 channel 2: rudder
- MPU6050 accelerometer and gyroscope data are readable.
- A complementary-filter roll/pitch estimate is available for bench testing.
- BMP280 temperature, pressure and estimated altitude data are readable.

### Not flight-ready yet

- Auto-level is currently an experimental bench test and does not yet behave as required.
- Sensor orientation and control-surface directions have not been finalized.
- MPU6050 gyro/accelerometer offsets have not been calibrated for the final installation.
- Servo mechanical centers and final travel limits are not finalized.
- The transmitter switch has not been mapped to an iBUS channel with the current FS-i6 configuration.
- Failsafe is not implemented and cannot currently be selected through the transmitter switch.
- ESC throttle and motor control are not part of the current safe bench test.
- No flight test is authorized at this stage.

## Hardware and Pin Assignment

## Avionics Diagram

The current avionics wiring and subsystem layout are shown below:

![Avionics diagram](docs/images/aviyonik.png)

### ESP32

| ESP32 pin | Function |
|---|---|
| GPIO21 | I2C SDA |
| GPIO22 | I2C SCL |
| GPIO16 | FS-iA6B iBUS UART2 RX |
| 3V3 | Sensor and PCA9685 logic supply |
| GND | Common ground |

### I2C bus

The MPU6050, BMP280 and PCA9685 share the same I2C bus in parallel:

```text
GPIO21 SDA ── MPU6050 SDA
            ├─ BMP280 SDA
            └─ PCA9685 SDA

GPIO22 SCL ── MPU6050 SCL
            ├─ BMP280 SCL
            └─ PCA9685 SCL
```

Expected addresses:

| Device | Address |
|---|---:|
| MPU6050 | `0x68` |
| BMP280 | `0x76` |
| PCA9685 | `0x40` |

### MPU6050

- VCC -> ESP32 3V3
- GND -> common GND
- SDA -> GPIO21
- SCL -> GPIO22
- AD0 -> GND for address `0x68`
- INT, XDA and XCL are not used in the current stage.

### BMP280

- VCC/VIN -> 3V3 according to the breakout-board labeling
- GND -> common GND
- SDA -> GPIO21
- SCL -> GPIO22
- CSB -> 3V3 for I2C mode
- SDO -> GND for address `0x76`

The physical breakout-board connections must be checked before permanent assembly.

### PCA9685 and servos

- VCC -> ESP32 3V3
- GND -> common GND
- SDA -> GPIO21
- SCL -> GPIO22
- OE -> GND
- V+ -> separate regulated 5 V servo supply from the XL4015
- Servo power ground -> common GND

Current fixed-wing channel mapping:

| iBUS channel | Function | PCA9685 output |
|---|---|---:|
| CH1 | Aileron | 0 |
| CH2 | Elevator | 1 |
| CH3 | Throttle, reserved for ESC | Not active |
| CH4 | Rudder | 2 |
| — | Spare | 3 |

The aileron servos are connected through a Y-cable to PCA9685 channel 0.

### iBUS level interface

The FS-iA6B iBUS signal is connected to GPIO16 through a resistor divider:

```text
FS-iA6B iBUS S ── 1 kOhm ──●── ESP32 GPIO16
                            │
                           10 kOhm
                            │
                           GND
```

The receiver signal ground and ESP32 ground are common. The receiver positive supply is not connected to GPIO16.

## PlatformIO Test Environments

### `esp32dev`

Current manual iBUS and PCA9685 servo test. It reads iBUS and drives the configured servo channels. Auto-level is not active in this environment.

### `sensor-test`

Independent sensor test. It scans the I2C bus and prints compact MPU6050 attitude-test and BMP280 data. The complementary-filter values are for bench observation only.

### `manual-sensor-test`

Combined bench test. It reads iBUS, reads both sensors and contains an experimental auto-level controller with conservative output limits. Auto-level is not finalized and must not be used for flight.

Serial monitor speed for all environments:

```text
115200 baud
```

## Development Plan

1. Complete permanent mechanical installation on the perfboard.
2. Align the MPU6050 axes with the aircraft frame.
3. Calibrate gyro and accelerometer offsets.
4. Set mechanical servo centers, directions and travel limits.
5. Resolve the transmitter switch-to-iBUS channel assignment.
6. Implement and test failsafe behavior.
7. Implement a selectable manual/stabilized mode.
8. Tune the attitude estimator and PID controllers.
9. Integrate ESC throttle control with strict bench safety procedures.
10. Perform ground tests before any flight test.

The final software architecture will be modular, with separate configuration, sensor, receiver, actuator, control and utility modules. Temporary test programs will be removed or archived only after the corresponding functionality is verified in the final architecture.

**Project status:** Hardware communication tests successful; flight-control integration and auto-level remain under development.
