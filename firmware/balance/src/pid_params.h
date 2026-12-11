#pragma once
#include <stddef.h>
#include <stdint.h>

// 실행 중 PID 계수 규격·허용 범위·원자적 갱신(SCRUM-363).
// 하드웨어·Arduino·FreeRTOS에 기대지 않는 순수 C++ 모듈(pio test -e native 호환).

constexpr float kPidKpMin = 0.0f;
constexpr float kPidKpMax = 200.0f;
constexpr float kPidKiMin = 0.0f;
constexpr float kPidKiMax = 100.0f;
constexpr float kPidKdMin = 0.0f;
constexpr float kPidKdMax = 50.0f;
constexpr float kPidTargetDegMin = -10.0f;
constexpr float kPidTargetDegMax = 10.0f;
// 속도·위치 PI 계수(SCRUM-367). vkp는 deg/(rev/s), vki는 deg/rev.
constexpr float kPidVkpMin = 0.0f;
constexpr float kPidVkpMax = 50.0f;
constexpr float kPidVkiMin = 0.0f;
constexpr float kPidVkiMax = 50.0f;

struct PidParams {
  float kp;
  float ki;
  float kd;
  float targetDeg;
  uint32_t revision;
  bool persisted;
  // 속도 루프(SCRUM-367)
  float vkp;
  float vki;
};

struct PidPatch {
  bool hasKp;
  float kp;
  bool hasKi;
  float ki;
  bool hasKd;
  float kd;
  bool hasTargetDeg;
  float targetDeg;
  // 속도 루프(SCRUM-367)
  bool hasVkp;
  float vkp;
  bool hasVki;
  float vki;
};

enum class PidError {
  None,
  InvalidParam,
  OutOfRange,
  MotorsRunning,
  NvsError,
  UnknownOp,
};

// 프로토콜(#ack1) 및 시리얼 오류 출력에 쓰는 고정 오류 코드 문자열.
const char* pidErrorName(PidError err);

// 안전한 기본값(6개 계수 모두 0, revision=0, persisted=false)을 돌려준다.
PidParams pidParamsDefault();

// 여섯 계수가 모두 유한 실수이고 허용 범위 안에 있는지 검사한다.
bool pidParamsValuesValid(const PidParams& p);

// 부분 갱신 패치를 원자적으로 검증·적용한다.
// 하나라도 유효하지 않으면 current를 1비트도 바꾸지 않고 오류 코드를 반환한다.
// 성공 시 값을 갱신하고 revision을 1 증가시키며 persisted=false로 둔다.
PidError pidParamsApplyPatch(PidParams& current, const PidPatch& patch);

// RAM 계수를 안전한 기본값(6개 계수 모두 0)으로 되돌리고 revision을 증가시키며 persisted=false로 둔다.
void pidParamsReset(PidParams& current);
