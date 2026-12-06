#include "bala_motor.h"

#include <M5Unified.h>

namespace bala {

namespace {

bool writeSpeedRaw(int16_t left, int16_t right) {
  const uint8_t buf[4] = {
      (uint8_t)((uint16_t)left >> 8), (uint8_t)((uint16_t)left & 0xFF),
      (uint8_t)((uint16_t)right >> 8), (uint8_t)((uint16_t)right & 0xFF),
  };
  return M5.In_I2C.writeRegister(kMotorAddr, kRegSpeed, buf, sizeof(buf), kI2cFreq);
}

}  // namespace

bool setMotorSpeed(int32_t left, int32_t right, int16_t* outLeft, int16_t* outRight) {
  const int16_t l = clampMotor(left, kMotorLimit);
  const int16_t r = clampMotor(right, kMotorLimit);
  if (outLeft) *outLeft = l;
  if (outRight) *outRight = r;
  return writeSpeedRaw(l, r);
}

bool stopMotors() { return writeSpeedRaw(0, 0); }

bool readEncoders(int32_t& left, int32_t& right) {
  uint8_t buf[8];
  if (!M5.In_I2C.readRegister(kMotorAddr, kRegEncoder, buf, sizeof(buf), kI2cFreq)) {
    return false;
  }
  left = (int32_t)((uint32_t)buf[0] << 24 | (uint32_t)buf[1] << 16 | (uint32_t)buf[2] << 8 | buf[3]);
  right = (int32_t)((uint32_t)buf[4] << 24 | (uint32_t)buf[5] << 16 | (uint32_t)buf[6] << 8 | buf[7]);
  return true;
}

}  // namespace bala
