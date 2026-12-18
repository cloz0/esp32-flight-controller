#include <Arduino.h>
#include <Wire.h>
#include <IBusBM.h>

// ESP32 I2C pins
constexpr uint8_t I2C_SDA_PIN = 21;
constexpr uint8_t I2C_SCL_PIN = 22;

// PCA9685 default I2C address and registers
constexpr uint8_t PCA9685_ADDRESS = 0x40;
constexpr uint8_t PCA9685_MODE1 = 0x00;
constexpr uint8_t PCA9685_MODE2 = 0x01;
constexpr uint8_t PCA9685_PRESCALE = 0xFE;
constexpr uint8_t PCA9685_LED0_ON_L = 0x06;

constexpr uint8_t FIRST_SERVO_CHANNEL = 0;
constexpr uint8_t LAST_SERVO_CHANNEL = 2;
constexpr uint8_t IBUS_RX_PIN = 16;
constexpr int8_t IBUS_TX_PIN = -1;
constexpr uint16_t IBUS_VALID_MIN_US = 800;
constexpr uint16_t IBUS_VALID_MAX_US = 2200;
constexpr uint16_t SERVO_MIN_US = 1000;
constexpr uint16_t SERVO_MAX_US = 2000;
constexpr uint16_t SERVO_CENTER_US = 1500;
constexpr uint16_t SERVO_OUTPUT_MIN_US = 1300;
constexpr uint16_t SERVO_OUTPUT_MAX_US = 1700;
constexpr int16_t SERVO_TRAVEL_PERCENT = 50;

bool pca9685Found = false;
IBusBM ibus;

void writeRegister(uint8_t reg, uint8_t value) {
  Wire.beginTransmission(PCA9685_ADDRESS);
  Wire.write(reg);
  Wire.write(value);
  Wire.endTransmission();
}

uint8_t readRegister(uint8_t reg) {
  Wire.beginTransmission(PCA9685_ADDRESS);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) {
    return 0;
  }

  if (Wire.requestFrom(PCA9685_ADDRESS, static_cast<uint8_t>(1)) != 1) {
    return 0;
  }

  return Wire.read();
}

bool isDevicePresent(uint8_t address) {
  Wire.beginTransmission(address);
  return Wire.endTransmission() == 0;
}

void setPca9685Pwm(uint8_t channel, uint16_t onCount, uint16_t offCount) {
  if (channel > 15) {
    return;
  }

  const uint8_t registerAddress = PCA9685_LED0_ON_L + 4 * channel;

  Wire.beginTransmission(PCA9685_ADDRESS);
  Wire.write(registerAddress);
  Wire.write(onCount & 0xFF);
  Wire.write((onCount >> 8) & 0x0F);
  Wire.write(offCount & 0xFF);
  Wire.write((offCount >> 8) & 0x0F);
  Wire.endTransmission();
}

void setServoPulseUs(uint8_t channel, uint16_t pulseUs) {
  // 50 Hz, 4096 counts per period: 4096 * 50 / 1,000,000 = 0.2048 count/us
  pulseUs = constrain(pulseUs, SERVO_MIN_US, SERVO_MAX_US);
  const uint16_t offCount = static_cast<uint16_t>((pulseUs * 4096UL * 50UL) / 1000000UL);
  setPca9685Pwm(channel, 0, offCount);
}

uint16_t scaleChannelToServoPulse(uint16_t channelValue) {
  const int32_t limitedValue = constrain(channelValue, SERVO_MIN_US, SERVO_MAX_US);
  const int32_t centeredValue = limitedValue - SERVO_CENTER_US;
  const int32_t scaledValue = SERVO_CENTER_US +
                              (centeredValue * SERVO_TRAVEL_PERCENT) / 100;
  return constrain(scaledValue, SERVO_OUTPUT_MIN_US, SERVO_OUTPUT_MAX_US);
}

void centerAllServos() {
  for (uint8_t channel = FIRST_SERVO_CHANNEL; channel <= LAST_SERVO_CHANNEL; ++channel) {
    setServoPulseUs(channel, SERVO_CENTER_US);
  }
}

void setAllServosPulseUs(uint16_t pulseUs) {
  for (uint8_t channel = FIRST_SERVO_CHANNEL; channel <= LAST_SERVO_CHANNEL; ++channel) {
    setServoPulseUs(channel, pulseUs);
  }
}

bool initializePca9685() {
  if (!isDevicePresent(PCA9685_ADDRESS)) {
    return false;
  }

  // Sleep before changing the PWM prescaler.
  writeRegister(PCA9685_MODE1, 0x10);
  delay(5);

  // 25 MHz oscillator, 4096 counts, 50 Hz PWM -> prescale approximately 121.
  writeRegister(PCA9685_PRESCALE, 121);

  // Restart with auto-increment enabled.
  writeRegister(PCA9685_MODE1, 0xA0);
  writeRegister(PCA9685_MODE2, 0x04); // totem-pole output
  delay(10);

  return true;
}

void scanI2cBus() {
  Serial.println("I2C scan basliyor...");
  uint8_t foundCount = 0;

  for (uint8_t address = 1; address < 127; ++address) {
    Wire.beginTransmission(address);
    if (Wire.endTransmission() == 0) {
      Serial.print("I2C cihaz bulundu: 0x");
      if (address < 16) {
        Serial.print('0');
      }
      Serial.println(address, HEX);
      ++foundCount;
    }
  }

  if (foundCount == 0) {
    Serial.println("I2C cihaz bulunamadi.");
  }
}

void setup() {
  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("PCA9685 servo test basliyor");
  Serial.println("I2C: SDA=GPIO21, SCL=GPIO22");
  Serial.println("Servo mapping: CH1->PCA0, CH2->PCA1, CH4->PCA2");
  Serial.println("iBUS: UART2 RX=GPIO16, 115200 8N1");

  Wire.begin(I2C_SDA_PIN, I2C_SCL_PIN);
  Wire.setClock(100000);

  ibus.begin(Serial2, 0, IBUS_RX_PIN, IBUS_TX_PIN);

  scanI2cBus();

  pca9685Found = initializePca9685();
  if (!pca9685Found) {
    Serial.println("HATA: PCA9685 0x40 adresinde bulunamadi.");
    return;
  }

  Serial.print("PCA9685 MODE1 = 0x");
  Serial.println(readRegister(PCA9685_MODE1), HEX);
  Serial.println("Servolar merkeze aliniyor...");
  centerAllServos();
}

void loop() {
  if (!pca9685Found) {
    delay(1000);
    return;
  }

  static uint32_t lastPrintTime = 0;
  static uint16_t lastValidChannel1 = SERVO_CENTER_US;
  static uint16_t lastValidChannel2 = SERVO_CENTER_US;
  static uint16_t lastValidChannel4 = SERVO_CENTER_US;
  const uint32_t now = millis();

  const uint16_t channel1 = ibus.readChannel(0);
  const uint16_t channel2 = ibus.readChannel(1);
  const uint16_t channel4 = ibus.readChannel(3);
  const bool channel1Valid = channel1 >= IBUS_VALID_MIN_US && channel1 <= IBUS_VALID_MAX_US;
  const bool channel2Valid = channel2 >= IBUS_VALID_MIN_US && channel2 <= IBUS_VALID_MAX_US;
  const bool channel4Valid = channel4 >= IBUS_VALID_MIN_US && channel4 <= IBUS_VALID_MAX_US;

  if (channel1Valid) {
    lastValidChannel1 = scaleChannelToServoPulse(channel1);
  }
  if (channel2Valid) {
    lastValidChannel2 = scaleChannelToServoPulse(channel2);
  }
  if (channel4Valid) {
    lastValidChannel4 = scaleChannelToServoPulse(channel4);
  }

  setServoPulseUs(0, lastValidChannel1);
  setServoPulseUs(1, lastValidChannel2);
  setServoPulseUs(2, lastValidChannel4);

  if (now - lastPrintTime < 200) {
    return;
  }

  lastPrintTime = now;

  Serial.print("CH1: ");
  Serial.print(channel1);
  Serial.print(" us | CH2: ");
  Serial.print(channel2);
  Serial.print(" us | CH4: ");
  Serial.print(channel4);
  Serial.print(" us | CH1: ");
  Serial.print(channel1Valid ? "gecerli" : "bekleniyor");
  Serial.print(" | CH2: ");
  Serial.print(channel2Valid ? "gecerli" : "bekleniyor");
  Serial.print(" | CH4: ");
  Serial.println(channel4Valid ? "gecerli" : "bekleniyor");
}
