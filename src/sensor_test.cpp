#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_MPU6050.h>
#include <Adafruit_BMP280.h>
#include <Adafruit_Sensor.h>
#include <math.h>

constexpr uint8_t I2C_SDA_PIN = 21;
constexpr uint8_t I2C_SCL_PIN = 22;
constexpr uint8_t MPU6050_ADDRESS = 0x68;
constexpr uint8_t BMP280_I2C_ADDRESS = 0x76;
constexpr float SEA_LEVEL_PRESSURE_HPA = 1013.25F;

Adafruit_MPU6050 mpu;
Adafruit_BMP280 bmp(&Wire);

bool mpuReady = false;
bool bmpReady = false;
bool attitudeInitialized = false;
float fusedRollDeg = 0.0F;
float fusedPitchDeg = 0.0F;
uint32_t lastMpuUpdateUs = 0;

void scanI2cBus() {
  Serial.println("I2C taramasi basliyor...");
  uint8_t deviceCount = 0;

  for (uint8_t address = 1; address < 127; ++address) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) {
      Serial.print("I2C cihaz bulundu: 0x");
      if (address < 0x10) {
        Serial.print('0');
      }
      Serial.println(address, HEX);
      ++deviceCount;
    }
  }

  if (deviceCount == 0) {
    Serial.println("I2C cihaz bulunamadi.");
  }
}

void setupMpu6050() {
  mpuReady = mpu.begin(MPU6050_ADDRESS, &Wire);
  if (!mpuReady) {
    Serial.println("HATA: MPU6050 0x68 adresinde bulunamadi.");
    return;
  }

  mpu.setAccelerometerRange(MPU6050_RANGE_2_G);
  mpu.setGyroRange(MPU6050_RANGE_250_DEG);
  mpu.setFilterBandwidth(MPU6050_BAND_21_HZ);
  Serial.println("MPU6050 hazir: 0x68");
}

void setupBmp280() {
  bmpReady = bmp.begin(BMP280_I2C_ADDRESS);
  if (!bmpReady) {
    Serial.println("HATA: BMP280 0x76 adresinde bulunamadi.");
    return;
  }

  bmp.setSampling(
      Adafruit_BMP280::MODE_NORMAL,
      Adafruit_BMP280::SAMPLING_X2,
      Adafruit_BMP280::SAMPLING_X16,
      Adafruit_BMP280::FILTER_X16,
      Adafruit_BMP280::STANDBY_MS_125);

  Serial.println("BMP280 hazir: 0x76");
}

void updateMpu6050Data(bool printOutput) {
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
  } else {
    // Complementary filter: gyro follows quick motion, accelerometer removes
    // long-term gyro drift while the sensor is not under strong acceleration.
    constexpr float gyroWeight = 0.98F;
    constexpr float accelWeight = 1.0F - gyroWeight;
    fusedRollDeg = gyroWeight * (fusedRollDeg + gyroRollDegPerSecond * deltaTime) +
                   accelWeight * accelRollDeg;
    fusedPitchDeg = gyroWeight * (fusedPitchDeg + gyroPitchDegPerSecond * deltaTime) +
                    accelWeight * accelPitchDeg;
  }

  if (!printOutput) {
    return;
  }

  Serial.print("ATT R=");
  Serial.print(fusedRollDeg, 1);
  Serial.print(" P=");
  Serial.print(fusedPitchDeg, 1);
  Serial.print(" | G=");
  Serial.print(gyroRollDegPerSecond, 1);
  Serial.print(",");
  Serial.print(gyroPitchDegPerSecond, 1);
  Serial.print(",");
  Serial.print(rotation.gyro.z * 180.0F / PI, 1);
  Serial.println(" dps");
}

void printBmp280Data() {
  const float temperature = bmp.readTemperature();
  const float pressureHpa = bmp.readPressure() / 100.0F;
  const float altitude = bmp.readAltitude(SEA_LEVEL_PRESSURE_HPA);

  Serial.print("BAR T=");
  Serial.print(temperature, 1);
  Serial.print("C | P=");
  Serial.print(pressureHpa, 1);
  Serial.print("hPa | H=");
  Serial.print(altitude, 1);
  Serial.println("m");
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("ESP32 sensor test basliyor");
  Serial.println("I2C SDA=GPIO21, SCL=GPIO22");

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(100000);

  scanI2cBus();
  setupMpu6050();
  setupBmp280();

  Serial.println("Sensor test hazir.");
}

void loop() {
  static uint32_t lastSampleTime = 0;
  static uint32_t lastMpuPrintTime = 0;
  const uint32_t now = millis();

  if (now - lastSampleTime < 20) {
    return;
  }
  lastSampleTime = now;

  if (mpuReady) {
    const bool printMpu = now - lastMpuPrintTime >= 500;
    if (printMpu) {
      lastMpuPrintTime = now;
    }
    updateMpu6050Data(printMpu);
  }

  static uint32_t lastBmpPrintTime = 0;
  if (bmpReady && now - lastBmpPrintTime >= 1000) {
    lastBmpPrintTime = now;
    printBmp280Data();
  }

  static uint32_t lastSeparatorTime = 0;
  if (now - lastSeparatorTime >= 1000) {
    lastSeparatorTime = now;
    Serial.println("----------------------------------------");
  }
}
