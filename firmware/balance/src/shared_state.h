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
  int16_t motorL;  // 이번에 보낸 속도 명령(상한으로 자른 뒤 값)
  int16_t motorR;
  int32_t encL;    // 마지막으로 읽은 엔코더 누적값
  int32_t encR;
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

// 모터 방향 시험(SCRUM-361) 데드맨: 화면/관리 태스크가 A를 누르고 있는 동안
// 20ms마다 "이 시각(millis)까지 돌려도 된다"를 갱신한다. 손을 떼거나 그 태스크가 멈추면
// 기한이 지나 제어 태스크가 스스로 멈춘다. 0이면 시험 없음.
void sharedSetMotorTestUntil(uint32_t untilMs);
uint32_t sharedReadMotorTestUntil();

void sharedRecordJitter(uint32_t dtUs);
JitterSummary sharedTakeJitterSummary();
