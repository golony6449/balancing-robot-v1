#pragma once
#include <stdint.h>

#include "drive_cmd.h"
#include "gyro_cal.h"
#include "imu_reader.h"
#include "jitter.h"
#include "mode.h"
#include "motor_safety.h"
#include "pid_params.h"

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
  // 안전 게이트(SCRUM-362)의 마지막 판단. 화면/관리 태스크가 표시·시리얼·비상 정지 판단에 쓴다.
  bool safetyAllow;
  SafetyReason safetyReason;
  // 바퀴 속도(SCRUM-366, counts/s, 앞 = +). raw는 50Hz 차분 평균, 필터는 EMA(α=0.7).
  float wheelSpeedRawCps;
  float wheelSpeedCps;
  // 속도 루프(SCRUM-367)가 각도 PID 목표에 더한 보정 각도(deg, 뒤 = -).
  float tiltOffsetDeg;
  // 조종 목표(SCRUM-438): drive_cmd 목표 상태의 출력(자르고·게이트·데드맨을 거친 값)과 그 이유.
  float driveSpeedRps;  // rev/s, 앞 = +
  float driveTurnDps;   // deg/s, 왼쪽 = +
  DriveReason driveReason;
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

// 비상 정지(SCRUM-362): 화면/관리 태스크가 버튼을 보고 요청 횟수를 하나씩 늘리고,
// 제어 태스크가 읽어 안전 게이트에 넣는다. 불리언 대신 단조 증가 카운터라서
// 두 태스크 주기 사이에 눌렀다 뗀 요청도 놓치지 않는다.
struct EstopCounts {
  uint32_t estop;  // 비상 정지 요청 누적
  uint32_t clear;  // 해제 요청 누적
};
void sharedRequestEstop();
void sharedRequestEstopClear();
EstopCounts sharedReadEstopCounts();

void sharedRecordJitter(uint32_t dtUs);
JitterSummary sharedTakeJitterSummary();

// 실행 중 PID 계수(SCRUM-363): Core 0(pid_service)이 갱신해 게시하고,
// Core 1 제어 태스크가 스핀락으로 스냅샷만 읽어 지터 영향을 없앤다.
void sharedPublishPidParams(const PidParams& params);
PidParams sharedReadPidParams();

// 조종 명령(#drv1, SCRUM-438): netTask(Core 0)가 서명·세션·순번 검증을 통과한 최신 명령만 게시한다.
// rxCount는 게시할 때마다 1씩 늘어, 제어 태스크(Core 1)가 바뀌었을 때만 목표 상태에 넣는다.
// 데드맨·상한·게이트 판단은 제어 태스크가 drive_cmd 목표 상태로 한다.
struct DriveCmdShared {
  float speedRps;   // 자르기 전 값(유한)
  float turnDps;
  uint32_t rxMs;    // netTask가 받은 millis
  uint32_t rxCount; // 단조 증가 게시 횟수
};
void sharedPublishDriveCmd(float speedRps, float turnDps, uint32_t rxMs);
DriveCmdShared sharedReadDriveCmd();
