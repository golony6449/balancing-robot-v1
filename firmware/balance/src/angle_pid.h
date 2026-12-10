// 각도 PID 제어기(SCRUM-364). 순수 C++이라 PC 단위 테스트(pio test -e native)에서 그대로 빌드된다.
// Arduino·M5·FreeRTOS 헤더를 포함하지 않는다.
//
// 부호 규약: 제어기 내부는 앞 = +, 뒤 = -. error = angleDeg - targetDeg.
// 모터 보드는 +가 뒤이므로, 보드에 쓰기 직전에만 anglePidToMotorBoardCmd()로 반전한다.
#pragma once

#include <stdint.h>

#include "pid_params.h"

// 한 틱에 적분할 수 있는 최대 시간(초). 정지 후 재개 등으로 dt가 크게 튀어도 적분이 폭주하지 않게 자른다.
constexpr float kAnglePidMaxDtSec = 0.1f;

struct AnglePidState {
  float integral;
};

struct AnglePidOutput {
  float p;
  float i;
  float d;
  float total;
  int16_t forwardCmd;  // 앞 = + 방향 명령 (보드 쓰기 전)
};

// 적분 상태를 0으로 되돌린다. 안전 게이트가 막았을 때 매 틱 호출한다.
void anglePidReset(AnglePidState& state);

// 한 틱의 PID 계산. 비정상 입력(NaN/Inf, dtSec <= 0, outputLimit <= 0)이면 0을 돌려주고 state를 바꾸지 않는다.
AnglePidOutput anglePidStep(AnglePidState& state, const PidParams& params, float angleDeg,
                            float rateDegPerSec, float dtSec, int16_t outputLimit);

// 앞 = + 명령을 모터 보드 부호(+ = 뒤)로 바꾼다. INT16_MIN은 오버플로하므로 INT16_MAX로 막는다.
int16_t anglePidToMotorBoardCmd(int16_t forwardCmd);
