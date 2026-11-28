#pragma once
#include <stdint.h>

struct ImuSample {
  float ax, ay, az;  // G
  float gx, gy, gz;  // deg/s
  uint32_t tMs;      // millis()
  bool ok;           // 읽기 성공
};

// M5.Imu.isEnabled() 결과를 돌려주고, 시리얼에 "imu: enabled" / "imu: not found"를 찍는다.
bool imuBegin();

// M5.Imu.update() 후 getAccel·getGyro로 한 샘플을 읽는다.
ImuSample imuRead();
