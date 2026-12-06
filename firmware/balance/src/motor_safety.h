#pragma once
#include <stdint.h>

#include "mode.h"

// 모터 안전 게이트(SCRUM-362): 모터를 돌려도 되는지 판단하는 단 하나의 자리.
// 제어 태스크는 모든 모터 명령을 safetyStep()의 allow를 보고 낸다(allow가 false면 0).
// 앞으로 각도 PID(SCRUM-364)가 들어와도 같은 자리를 지난다.
// Arduino·M5·FreeRTOS를 쓰지 않는 순수 C++이라 PC 단위 테스트(pio test -e native)로 검증한다.

// 이 각도(도)를 넘게 기울면 넘어지는 중으로 보고 모터를 막고 래치한다.
// 밸런싱 로봇이 이만큼 기울면 바퀴로 되살리기 어렵고, 넘어진 채 바퀴가 계속 도는 것이 더 위험하다.
// 40.0°는 허용, 40.0°를 넘으면 막는다.
constexpr float kTiltTripDeg = 40.0f;
// 래치가 풀리려면 이 각도(도) 안으로 돌아와야 한다(히스테리시스).
// 트립 각도 근처에서 막힘·풀림이 떨리듯 반복되지 않게, 똑바로 세운 것이 확실할 때만 다시 무장한다.
constexpr float kTiltRearmDeg = 10.0f;

// 모터가 막힌 이유(화면·시리얼 표시용). 여러 개면 EStop > Tilt > Sensor > Mode > Rearm 순으로 하나만 보인다.
enum class SafetyReason : uint8_t {
  None,    // 막지 않음(요청이 없으면 allow는 false지만 이유는 None)
  Mode,    // NORMAL 모드가 아님(USB 연결·유선 모드). 래치 없음
  Sensor,  // IMU 읽기 실패 또는 각도 NaN. 래치
  Tilt,    // 기울기가 kTiltTripDeg를 넘음. 래치
  EStop,   // 비상 정지. 래치(해제 요청이 올 때까지)
  Rearm,   // 래치는 풀렸지만 요청(A)을 아직 한 번도 떼지 않음. 떼었다 다시 눌러야 돈다
};

// 50Hz 판단마다 넣는 입력.
struct SafetyInput {
  Mode mode;
  bool imuOk;            // 이번 틱 IMU 읽기 성공
  float filterDeg;       // 상보 필터 각도(앞 +, 뒤 -). NaN 가능
  bool motorRequested;   // 사람이 모터를 돌리라고 하고 있음(지금은 A 데드맨 기한이 살아 있음)
  uint32_t estopCount;       // 비상 정지 요청 누적 횟수(단조 증가)
  uint32_t estopClearCount;  // 비상 정지 해제 요청 누적 횟수(단조 증가)
};

struct SafetyOutput {
  bool allow;           // true일 때만 0이 아닌 모터 명령을 낸다
  SafetyReason reason;  // 막힌 이유(표시용)
};

// 게이트 상태. safetyInit()으로 시작한다.
struct SafetyState {
  bool tiltLatched;
  bool sensorLatched;
  bool estopLatched;
  // 무장: 래치가 걸리면 false가 되고, 래치가 모두 풀린 상태에서 요청이 없는(손을 뗀) 것을 본 뒤에 true.
  // 부팅 직후에도 false로 시작한다(전원을 켤 때 이미 누르고 있던 요청으로는 돌지 않는다).
  bool armed;
  uint32_t lastEstopCount;
  uint32_t lastEstopClearCount;
};

// 지금 카운터 값을 "이미 본 값"으로 두고 시작한다(시작 전 값으로 비상 정지가 걸리지 않게).
void safetyInit(SafetyState& st, uint32_t estopCount, uint32_t estopClearCount);

// 한 걸음 판단. 래치를 갱신하고 allow·reason을 돌려준다.
SafetyOutput safetyStep(SafetyState& st, const SafetyInput& in);

// 시리얼 상태 줄의 safety= 값(소문자).
const char* safetyReasonName(SafetyReason r);
