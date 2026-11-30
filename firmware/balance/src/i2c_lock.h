#pragma once
#include <stdint.h>

// 내부 I2C 버스(M5.In_I2C: IMU 0x68, 모터 0x3A, 전원 0x75) 보호용 FreeRTOS 뮤텍스.
// setup()에서 태스크를 띄우기 전에 한 번 호출한다.
bool i2cLockInit();

// RAII 잠금 가드. 소멸 시 자동으로 반납한다.
class I2cGuard {
 public:
  explicit I2cGuard(uint32_t timeoutMs = 50);
  ~I2cGuard();

  I2cGuard(const I2cGuard&) = delete;
  I2cGuard& operator=(const I2cGuard&) = delete;

  bool locked() const { return locked_; }

 private:
  bool locked_ = false;
};
