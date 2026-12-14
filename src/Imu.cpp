#include "Imu.h"

#include <Arduino.h>
#include <Wire.h>

namespace {
constexpr uint8_t imuAddress = 0x6A;
constexpr uint8_t identityRegister = 0x0F;
constexpr uint8_t expectedIdentity = 0x6A;
constexpr uint8_t accelControlRegister = 0x10;
constexpr uint8_t gyroControlRegister = 0x11;
constexpr uint8_t interfaceControlRegister = 0x12;
constexpr uint8_t firstOutputRegister = 0x22;

bool writeRegister(uint8_t reg, uint8_t value) {
  Wire1.beginTransmission(imuAddress);
  Wire1.write(reg);
  Wire1.write(value);
  return Wire1.endTransmission() == 0;
}

bool readRegisters(uint8_t reg, uint8_t* data, size_t length) {
  Wire1.beginTransmission(imuAddress);
  Wire1.write(reg);
  if (Wire1.endTransmission() != 0 ||
      Wire1.requestFrom(imuAddress, length) != length) {
    return false;
  }
  for (size_t i = 0; i < length; ++i) data[i] = Wire1.read();
  return true;
}

int16_t readLe16(const uint8_t* bytes) {
  return static_cast<int16_t>(bytes[0] | (bytes[1] << 8));
}
}  // namespace

bool startImu() {
  pinMode(PIN_LSM6DS3TR_C_POWER, OUTPUT);
  // The Sense powers its IMU from a GPIO. Use the drive setting in Seeed's driver.
  nrf_gpio_cfg(g_ADigitalPinMap[PIN_LSM6DS3TR_C_POWER], NRF_GPIO_PIN_DIR_OUTPUT,
               NRF_GPIO_PIN_INPUT_DISCONNECT, NRF_GPIO_PIN_NOPULL,
               NRF_GPIO_PIN_H0H1, NRF_GPIO_PIN_NOSENSE);
  digitalWrite(PIN_LSM6DS3TR_C_POWER, HIGH);
  delay(20);
  Wire1.begin();
  uint8_t id;
  return readRegisters(identityRegister, &id, 1) && id == expectedIdentity &&
         writeRegister(interfaceControlRegister, 0x44) &&  // Hold data during reads and increment the address.
         writeRegister(accelControlRegister, 0x44) &&     // 104 Hz, ±16 g.
         writeRegister(gyroControlRegister, 0x4C);        // 104 Hz, ±2000 degrees/s.
}

ReadResult readMotion(MotionSample& sample) {
  // The IMU returns three gyro readings, then three acceleration readings.
  uint8_t data[12];
  if (!readRegisters(firstOutputRegister, data, sizeof(data))) return ReadResult::failed;
  bool clipped = false;
  for (size_t axis = 0; axis < 3; ++axis) {
    sample.gyro[axis] = readLe16(data + axis * 2);
    sample.accel[axis] = readLe16(data + 6 + axis * 2);
    if (abs(sample.accel[axis]) >= 32760 || abs(sample.gyro[axis]) >= 32760) {
      clipped = true;
    }
  }
  return clipped ? ReadResult::clipped : ReadResult::valid;
}
