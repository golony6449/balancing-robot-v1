// 엔코더 바퀴 속도 계산(SCRUM-366). 순수 C++이라 PC 단위 테스트(pio test -e native)에서 그대로 빌드된다.
// Arduino·M5·FreeRTOS 헤더를 포함하지 않는다.
//
// 부호·단위 규약(SCRUM-361 실측): encL·encR은 앞으로 굴리면 +, 뒤로 굴리면 -(양쪽 부호 동일).
// 속도 단위는 counts/s(cps), 앞 = +, 뒤 = -. 한 바퀴 ≈ 370~390 카운트.
#pragma once

#include <stdint.h>

// EMA 계수. 50Hz에서 시간 상수 τ ≈ 0.047초.
constexpr float kWheelSpeedDefaultAlpha = 0.7f;
// 이보다 짧은 dt는 믿지 않는다(1ms 미만 방어).
constexpr float kWheelSpeedMinDtSec = 0.001f;
// 이보다 긴 dt는 장시간 단절로 보고 기준점을 새로 잡는다(500ms 초과).
constexpr float kWheelSpeedMaxDtSec = 0.5f;

struct WheelSpeedState {
  bool initialized;
  int32_t prevEncL;
  int32_t prevEncR;
  float filteredCps;
};

struct WheelSpeedOutput {
  bool valid;         // 이번 호출에서 실제 속도를 계산했는지
  float rawLeftCps;   // 좌측 바퀴 원시 속도(cps)
  float rawRightCps;  // 우측 바퀴 원시 속도(cps)
  float rawAvgCps;    // 좌우 평균 원시 속도(cps)
  float filteredCps;  // EMA 필터 속도(cps)
};

// 기준점과 필터 상태를 지운다. 다음 호출이 첫 읽기처럼 동작한다.
void wheelSpeedReset(WheelSpeedState& state);

// 새 엔코더 누적값과 지난 시간(dtSec)으로 바퀴 속도를 계산한다.
// 첫 호출은 기준점만 저장하고 valid=false를 돌려준다(부팅 직후 큰 스파이크 방지).
WheelSpeedOutput wheelSpeedStep(WheelSpeedState& state, int32_t encL, int32_t encR, float dtSec,
                                float alpha = kWheelSpeedDefaultAlpha);
