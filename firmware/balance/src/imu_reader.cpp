#include "imu_reader.h"

#include <M5Unified.h>

bool imuBegin() {
  const bool enabled = M5.Imu.isEnabled();
  Serial.println(enabled ? "imu: enabled" : "imu: not found");
  return enabled;
}

ImuSample imuRead() {
  ImuSample s = {};
  s.tMs = millis();
  if (!M5.Imu.isEnabled()) {
    s.ok = false;
    return s;
  }
  M5.Imu.update();
  s.ok = M5.Imu.getAccel(&s.ax, &s.ay, &s.az) && M5.Imu.getGyro(&s.gx, &s.gy, &s.gz);
  return s;
}
