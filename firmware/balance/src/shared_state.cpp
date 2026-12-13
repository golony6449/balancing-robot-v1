#include "shared_state.h"

#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <math.h>

namespace {

// 두 코어(제어 Core 1, 화면/관리 Core 0)가 함께 쓰는 상태를 보호하는 짧은 임계구역용 스핀락.
portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;

ControlSnapshot latestSnapshot = {};
JitterStats jitterStats = {};
UiMeta latestUiMeta = {Mode::Charging, 0, 0};
uint32_t motorTestUntilMs = 0;
EstopCounts estopCounts = {0, 0};
PidParams latestPidParams = pidParamsDefault();
DriveCmdShared latestDriveCmd = {0.0f, 0.0f, 0, 0};

}  // namespace

void sharedStateInit(CalSource cal) {
  portENTER_CRITICAL(&stateMux);
  latestSnapshot = {};
  latestSnapshot.tiltDeg = NAN;
  latestSnapshot.gyroDeg = 0.0f;
  latestSnapshot.filterDeg = NAN;
  latestSnapshot.motorOk = true;
  latestSnapshot.cal = cal;
  latestSnapshot.seq = 0;
  latestSnapshot.safetyAllow = false;
  latestSnapshot.safetyReason = SafetyReason::Rearm;
  latestSnapshot.driveSpeedRps = 0.0f;
  latestSnapshot.driveTurnDps = 0.0f;
  latestSnapshot.driveReason = DriveReason::Rearm;  // 부팅 직후 조종은 중립 대기
  jitterReset(jitterStats);
  // 초기 안전 기본값: 모드 불명이면 충전(모터 차단)으로 두고 지터는 아직 없다.
  latestUiMeta = {Mode::Charging, 0, 0};
  motorTestUntilMs = 0;
  estopCounts = {0, 0};
  latestPidParams = pidParamsDefault();
  latestDriveCmd = {0.0f, 0.0f, 0, 0};
  portEXIT_CRITICAL(&stateMux);
}

// 제어 태스크가 계산을 마친 스냅샷을 한 번에 복사한다(중간 상태를 읽히지 않는다).
void sharedPublishControl(const ControlSnapshot& snap) {
  portENTER_CRITICAL(&stateMux);
  latestSnapshot = snap;
  portEXIT_CRITICAL(&stateMux);
}

ControlSnapshot sharedReadControl() {
  portENTER_CRITICAL(&stateMux);
  const ControlSnapshot copy = latestSnapshot;
  portEXIT_CRITICAL(&stateMux);
  return copy;
}

void sharedPublishUiMeta(const UiMeta& meta) {
  portENTER_CRITICAL(&stateMux);
  latestUiMeta = meta;
  portEXIT_CRITICAL(&stateMux);
}

UiMeta sharedReadUiMeta() {
  portENTER_CRITICAL(&stateMux);
  const UiMeta copy = latestUiMeta;
  portEXIT_CRITICAL(&stateMux);
  return copy;
}

void sharedSetMotorTestUntil(uint32_t untilMs) {
  portENTER_CRITICAL(&stateMux);
  motorTestUntilMs = untilMs;
  portEXIT_CRITICAL(&stateMux);
}

uint32_t sharedReadMotorTestUntil() {
  portENTER_CRITICAL(&stateMux);
  const uint32_t copy = motorTestUntilMs;
  portEXIT_CRITICAL(&stateMux);
  return copy;
}

void sharedRequestEstop() {
  portENTER_CRITICAL(&stateMux);
  ++estopCounts.estop;
  portEXIT_CRITICAL(&stateMux);
}

void sharedRequestEstopClear() {
  portENTER_CRITICAL(&stateMux);
  ++estopCounts.clear;
  portEXIT_CRITICAL(&stateMux);
}

EstopCounts sharedReadEstopCounts() {
  portENTER_CRITICAL(&stateMux);
  const EstopCounts copy = estopCounts;
  portEXIT_CRITICAL(&stateMux);
  return copy;
}

void sharedRecordJitter(uint32_t dtUs) {
  portENTER_CRITICAL(&stateMux);
  jitterAdd(jitterStats, dtUs);
  portEXIT_CRITICAL(&stateMux);
}

JitterSummary sharedTakeJitterSummary() {
  portENTER_CRITICAL(&stateMux);
  const JitterSummary out = jitterFinish(jitterStats);
  portEXIT_CRITICAL(&stateMux);
  return out;
}

void sharedPublishPidParams(const PidParams& params) {
  portENTER_CRITICAL(&stateMux);
  latestPidParams = params;
  portEXIT_CRITICAL(&stateMux);
}

PidParams sharedReadPidParams() {
  portENTER_CRITICAL(&stateMux);
  const PidParams copy = latestPidParams;
  portEXIT_CRITICAL(&stateMux);
  return copy;
}

void sharedPublishDriveCmd(float speedRps, float turnDps, uint32_t rxMs) {
  portENTER_CRITICAL(&stateMux);
  latestDriveCmd.speedRps = speedRps;
  latestDriveCmd.turnDps = turnDps;
  latestDriveCmd.rxMs = rxMs;
  ++latestDriveCmd.rxCount;
  portEXIT_CRITICAL(&stateMux);
}

DriveCmdShared sharedReadDriveCmd() {
  portENTER_CRITICAL(&stateMux);
  const DriveCmdShared copy = latestDriveCmd;
  portEXIT_CRITICAL(&stateMux);
  return copy;
}
