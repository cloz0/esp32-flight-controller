#include <Arduino.h>
#include <Wire.h>
#include <IBusBM.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_Sensor.h>
#include <math.h>

constexpr uint8_t I2C_SDA_PIN = 21;
constexpr uint8_t I2C_SCL_PIN = 22;
constexpr uint8_t IBUS_RX_PIN = 16;
constexpr int8_t IBUS_TX_PIN = -1;

constexpr uint8_t PCA9685_ADDRESS = 0x40;
constexpr uint8_t PCA9685_MODE1 = 0x00;
constexpr uint8_t PCA9685_MODE2 = 0x01;
constexpr uint8_t PCA9685_PRESCALE = 0xFE;
constexpr uint8_t PCA9685_LED0_ON_L = 0x06;

constexpr uint8_t MPU6050_ADDRESS = 0x68;
constexpr uint8_t BMP280_I2C_ADDRESS = 0x76;

constexpr uint16_t IBUS_VALID_MIN_US = 800;
constexpr uint16_t IBUS_VALID_MAX_US = 2200;
constexpr uint16_t SERVO_MIN_US = 1000;
constexpr uint16_t SERVO_MAX_US = 2000;
constexpr uint16_t SERVO_CENTER_US = 1500;
constexpr uint16_t SERVO_OUTPUT_MIN_US = 1300;
constexpr uint16_t SERVO_OUTPUT_MAX_US = 1700;
constexpr int16_t SERVO_TRAVEL_PERCENT = 50;
constexpr float SEA_LEVEL_PRESSURE_HPA = 1013.25F;

// Bench-only auto-level parameters. Servo direction signs will be calibrated
// after the final sensor and control-surface installation.
constexpr float MAX_ROLL_TARGET_DEG = 25.0F;
constexpr float MAX_PITCH_TARGET_DEG = 20.0F;
constexpr float ROLL_KP_US_PER_DEG = 4.0F;
constexpr float PITCH_KP_US_PER_DEG = 4.0F;
constexpr float ROLL_CONTROL_SIGN = 1.0F;
constexpr float PITCH_CONTROL_SIGN = 1.0F;
constexpr int16_t MAX_AUTO_CORRECTION_US = 150;

IBusBM ibus;
Adafruit_MPU6050 mpu;
Adafruit_BMP280 bmp(&Wire);

bool pca9685Ready = false;
bool mpuReady = false;
bool bmpReady = false;

bool attitudeInitialized = false;
float fusedRollDeg = 0.0F;
float fusedPitchDeg = 0.0F;
uint32_t lastMpuUpdateUs = 0;

void writePcaRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(PCA9685_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

bool i2cDevicePresent(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

void scanI2cBus() {
  Serial.println("I2C taramasi:");
  for (uint8_t address = 1; address < 127; ++address) {
    if (i2cDevicePresent(address)) {
      Serial.print("  0x");
      if (address < 0x10) {
        Serial.print('0');
      }
      Serial.println(address, HEX);
    }
  }
}

void setPcaPwm(uint8_t channel, uint16_t onCount, uint16_t offCount) {
  if (channel > 15) {
    return;
  }

  const uint8_t registerAddress = PCA9685_LED0_ON_L + (4 * channel);
  Wire.beginTransmission(PCA9685_ADDRESS);
  Wire.write(registerAddress);
  Wire.write(onCount & 0xFF);
  Wire.write((onCount >> 8) & 0x0F);
  Wire.write(offCount & 0xFF);
  Wire.write((offCount >> 8) & 0x0F);
  Wire.endTransmission();
}

void setServoPulseUs(uint8_t channel, uint16_t pulseUs) {
  pulseUs = constrain(pulseUs, SERVO_MIN_US, SERVO_MAX_US);
  const uint16_t offCount = static_cast<uint16_t>(
      (pulseUs * 4096UL * 50UL) / 1000000UL);
  setPcaPwm(channel, 0, offCount);
}

void centerServos() {
  setServoPulseUs(0, SERVO_CENTER_US);
  setServoPulseUs(1, SERVO_CENTER_US);
  setServoPulseUs(2, SERVO_CENTER_US);
}

uint16_t scaleChannelToServoPulse(uint16_t channelValue) {
  const int32_t limitedValue = constrain(channelValue, SERVO_MIN_US, SERVO_MAX_US);
  const int32_t centeredValue = limitedValue - SERVO_CENTER_US;
  const int32_t scaledValue = SERVO_CENTER_US +
                              (centeredValue * SERVO_TRAVEL_PERCENT) / 100;
  return constrain(scaledValue, SERVO_OUTPUT_MIN_US, SERVO_OUTPUT_MAX_US);
}

float channelToTargetAngle(uint16_t channelValue, float maximumAngleDeg) {
  const float limitedValue = constrain(
      static_cast<float>(channelValue),
      static_cast<float>(SERVO_MIN_US),
      static_cast<float>(SERVO_MAX_US));
  const float normalizedValue = (limitedValue - SERVO_CENTER_US) / 500.0F;
  return normalizedValue * maximumAngleDeg;
}

uint16_t correctionToServoPulse(float correctionUs) {
  const float limitedCorrection = constrain(
      correctionUs,
      -static_cast<float>(MAX_AUTO_CORRECTION_US),
      static_cast<float>(MAX_AUTO_CORRECTION_US));
  const int32_t pulse = static_cast<int32_t>(SERVO_CENTER_US + limitedCorrection);
  return constrain(pulse, SERVO_OUTPUT_MIN_US, SERVO_OUTPUT_MAX_US);
}

bool initializePca9685() {
  if (!i2cDevicePresent(PCA9685_ADDRESS)) {
    return false;
  }

  writePcaRegister(PCA9685_MODE1, 0x10);
  delay(5);
  writePcaRegister(PCA9685_PRESCALE, 121);
  writePcaRegister(PCA9685_MODE1, 0xA0);
  writePcaRegister(PCA9685_MODE2, 0x04);
  delay(10);
  return true;
}

void initializeSensors() {
  mpuReady = mpu.begin(MPU6050_ADDRESS, &Wire);
  if (mpuReady) {
    mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
    mpu.setGyroRange(MPU6050_RANGE_250_DEG);
    mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
    Serial.println("MPU6050 OK");
  } else {
    Serial.println("MPU6050 bulunamadi");
  }

  bmpReady = bmp.begin(BMP280_I2C_ADDRESS);
  if (bmpReady) {
    bmp.setSampling(
        Adafruit_BMP280::MODE_NORMAL,
        Adafruit_BMP280::SAMPLING_X2,
        Adafruit_BMP280::SAMPLING_X16,
        Adafruit_BMP280::FILTER_X16,
        Adafruit_BMP280::STANDBY_MS_125);
    Serial.println("BMP280 OK");
  } else {
    Serial.println("BMP280 bulunamadi");
  }
}

void updateAttitude() {
  if (!mpuReady) {
    return;
  }

  sensors_event_t acceleration;
  sensors_event_t rotation;
  sensors_event_t temperature;
  mpu.getEvent(&acceleration, &rotation, &temperature);

  const float accelRollDeg = atan2f(
      acceleration.acceleration.y,
      acceleration.acceleration.z) * 180.0F / PI;
  const float accelPitchDeg = atan2f(
      -acceleration.acceleration.x,
      sqrtf(acceleration.acceleration.y * acceleration.acceleration.y +
            acceleration.acceleration.z * acceleration.acceleration.z)) *
      180.0F / PI;

  const float gyroRollDegPerSecond = rotation.gyro.x * 180.0F / PI;
  const float gyroPitchDegPerSecond = rotation.gyro.y * 180.0F / PI;

  const uint32_t nowUs = micros();
  float deltaTime = 0.02F;
  if (lastMpuUpdateUs != 0) {
    deltaTime = (nowUs - lastMpuUpdateUs) / 1000000.0F;
    deltaTime = constrain(deltaTime, 0.001F, 0.1F);
  }
  lastMpuUpdateUs = nowUs;

  if (!attitudeInitialized) {
    fusedRollDeg = accelRollDeg;
    fusedPitchDeg = accelPitchDeg;
    attitudeInitialized = true;
    return;
  }

  constexpr float gyroWeight = 0.98F;
  constexpr float accelWeight = 1.0F - gyroWeight;
  fusedRollDeg = gyroWeight * (fusedRollDeg + gyroRollDegPerSecond * deltaTime) +
                 accelWeight * accelRollDeg;
  fusedPitchDeg = gyroWeight * (fusedPitchDeg + gyroPitchDegPerSecond * deltaTime) +
                  accelWeight * accelPitchDeg;
}

void printStatus() {
  const uint16_t channel1 = ibus.readChannel(0);
  const uint16_t channel2 = ibus.readChannel(1);
  const uint16_t channel4 = ibus.readChannel(3);

  Serial.print("RC ");
  Serial.print(channel1);
  Serial.print(",");
  Serial.print(channel2);
  Serial.print(",");
  Serial.print(channel4);
  Serial.print(" | AUTO=ON | ATT R=");
  Serial.print(fusedRollDeg, 1);
  Serial.print(" P=");
  Serial.print(fusedPitchDeg, 1);

  if (bmpReady) {
    Serial.print(" | BAR ");
    Serial.print(bmp.readPressure() / 100.0F, 1);
    Serial.print("hPa ");
    Serial.print(bmp.readAltitude(SEA_LEVEL_PRESSURE_HPA), 1);
    Serial.print("m");
  }
  Serial.println();
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("Manual + sensor test basliyor");
  Serial.println("Auto-level BENCH TEST: ACIK");
  Serial.println("GPIO21 SDA | GPIO22 SCL | GPIO16 iBUS RX");

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(100000);
  ibus.begin(Serial2, 0, IBUS_RX_PIN, IBUS_TX_PIN);

  scanI2cBus();
  pca9685Ready = initializePca9685();
  initializeSensors();

  if (pca9685Ready) {
    centerServos();
    Serial.println("PCA9685 OK; auto-level bench control active");
  } else {
    Serial.println("PCA9685 bulunamadi; servo kontrolu kapali");
  }
}

void loop() {
  static uint32_t lastUpdateTime = 0;
  static uint32_t lastPrintTime = 0;
  const uint32_t now = millis();

  if (now - lastUpdateTime < 20) {
    return;
  }
  lastUpdateTime = now;

  updateAttitude();

  if (pca9685Ready) {
    const uint16_t channel1 = ibus.readChannel(0);
    const uint16_t channel2 = ibus.readChannel(1);
    const uint16_t channel4 = ibus.readChannel(3);
    const bool rcSignalValid =
        channel1 >= IBUS_VALID_MIN_US && channel1 <= IBUS_VALID_MAX_US &&
        channel2 >= IBUS_VALID_MIN_US && channel2 <= IBUS_VALID_MAX_US &&
        channel4 >= IBUS_VALID_MIN_US && channel4 <= IBUS_VALID_MAX_US;

    if (rcSignalValid && mpuReady && attitudeInitialized) {
      const float targetRollDeg = channelToTargetAngle(channel1, MAX_ROLL_TARGET_DEG);
      const float targetPitchDeg = channelToTargetAngle(channel2, MAX_PITCH_TARGET_DEG);
      const float rollErrorDeg = targetRollDeg - fusedRollDeg;
      const float pitchErrorDeg = targetPitchDeg - fusedPitchDeg;

      const float rollCorrectionUs = ROLL_CONTROL_SIGN *
                                     ROLL_KP_US_PER_DEG * rollErrorDeg;
      const float pitchCorrectionUs = PITCH_CONTROL_SIGN *
                                      PITCH_KP_US_PER_DEG * pitchErrorDeg;

      // PCA9685 channel 0: aileron, channel 1: elevator, channel 2: rudder.
      setServoPulseUs(0, correctionToServoPulse(rollCorrectionUs));
      setServoPulseUs(1, correctionToServoPulse(pitchCorrectionUs));
      setServoPulseUs(2, scaleChannelToServoPulse(channel4));
    } else {
      centerServos();
    }
  }

  if (now - lastPrintTime >= 500) {
    lastPrintTime = now;
    printStatus();
  }
}
