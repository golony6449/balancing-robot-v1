#include "bala_motor.h"

#include <M5Unified.h>

namespace bala {

bool stopMotors() {
  const uint8_t zero[4] = {0, 0, 0, 0};
  return M5.In_I2C.writeRegister(kMotorAddr, kRegSpeed, zero, sizeof(zero), kI2cFreq);
}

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
