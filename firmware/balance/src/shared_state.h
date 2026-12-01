#pragma once
#include <stdint.h>

#include "gyro_cal.h"
#include "imu_reader.h"
#include "jitter.h"
#include "mode.h"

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

// 화면/관리 태스크(Core 0)가 갱신해 두고, 제어 태스크(Core 1)가 텔레메트리 샘플을
// 만들 때 스핀락으로 읽는 가벼운 메타데이터. Core 1이 I2C·긴 뮤텍스를 기다리지 않게 한다.
struct UiMeta {
  Mode mode;
  int batteryLevel;
  uint32_t lastJitterMaxUs;
};

void sharedStateInit(CalSource cal);
void sharedPublishControl(const ControlSnapshot& snap);
ControlSnapshot sharedReadControl();

void sharedPublishUiMeta(const UiMeta& meta);
UiMeta sharedReadUiMeta();

void sharedRecordJitter(uint32_t dtUs);
JitterSummary sharedTakeJitterSummary();
