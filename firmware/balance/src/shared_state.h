#pragma once
#include <stdint.h>

#include "gyro_cal.h"
#include "imu_reader.h"
#include "jitter.h"

// 제어 태스크(Core 1)가 계산을 마친 뒤 한 번에 게시하는 상태 스냅샷.
struct ControlSnapshot {
  uint32_t seq;
  ImuSample imu;
  float tiltDeg;
  float gyroDeg;
  float filterDeg;
  bool motorOk;
  CalSource cal;
};

void sharedStateInit(CalSource cal);
void sharedPublishControl(const ControlSnapshot& snap);
ControlSnapshot sharedReadControl();

void sharedRecordJitter(uint32_t dtUs);
JitterSummary sharedTakeJitterSummary();
