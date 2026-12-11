// 속도·위치 PI 루프(SCRUM-367). 순수 C++이라 PC 단위 테스트(pio test -e native)에서 그대로 빌드된다.
// Arduino·M5·FreeRTOS 헤더를 포함하지 않는다.
//
// 부호 규약(SCRUM-361/366 실측): wheelSpeedCps는 앞으로 굴러가면 +, 뒤로 가면 -.
// tiltOffsetDeg = clamp(-(vkp * speedRps + vki * posRev), -maxTiltDeg, +maxTiltDeg)를
// 안쪽 각도 PID의 목표 각도에 더한다. 앞으로 달리면 목표가 뒤(-)로 가서 감속한다.
#pragma once

constexpr float kSpeedLoopCountsPerRev = 380.0f;  // Bala2 엔코더 실측 370~390 counts/rev 중앙값
constexpr float kSpeedLoopMaxTiltDeg = 6.0f;      // 목표 각도 보정 절대 상한(±6°)
constexpr float kSpeedLoopMaxDtSec = 0.2f;        // 단일 스텝 적분 dt 상한(장시간 지연 방어)

struct SpeedLoopState {
  float posRev;  // 적분 위치(바퀴 회전 수, 앞 = +)
};

struct SpeedLoopOutput {
  float speedRps;       // 정규화 속도 (rev/s, 앞 = +)
  float pDeg;           // 속도 비례 항 (-vkp * speedRps)
  float iDeg;           // 위치 적분 항 (-vki * posRev)
  float tiltOffsetDeg;  // 최종 보정 각도 ([-maxTiltDeg, +maxTiltDeg])
};

// 적분 위치를 지운다. 안전 게이트가 막혔을 때 매 틱 호출한다.
void speedLoopReset(SpeedLoopState& state);

// 한 스텝의 속도·위치 PI 계산. 비정상 입력(!isfinite, dtSec <= 0, maxTiltDeg <= 0,
// vkp < 0, vki < 0)이면 state를 바꾸지 않고 전부 0을 돌려준다.
SpeedLoopOutput speedLoopStep(SpeedLoopState& state, float vkp, float vki,
                              float wheelSpeedCps, float dtSec,
                              float maxTiltDeg = kSpeedLoopMaxTiltDeg);
