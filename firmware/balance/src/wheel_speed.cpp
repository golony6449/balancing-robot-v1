#include "wheel_speed.h"

#include <cmath>
#include <stdint.h>

void wheelSpeedReset(WheelSpeedState& state) {
  state.initialized = false;
  state.prevEncL = 0;
  state.prevEncR = 0;
  state.filteredCps = 0.0f;
}

WheelSpeedOutput wheelSpeedStep(WheelSpeedState& state, int32_t encL, int32_t encR, float dtSec,
                                float alpha) {
  // 1. 첫 호출: 기준점만 잡고 속도는 내지 않는다.
  if (!state.initialized) {
    state.prevEncL = encL;
    state.prevEncR = encR;
    state.initialized = true;
    state.filteredCps = 0.0f;
    return {false, 0.0f, 0.0f, 0.0f, 0.0f};
  }

  // 2. 비정상 dt. NaN·Inf·너무 짧은 dt는 상태를 건드리지 않는다.
  if (!std::isfinite(dtSec) || dtSec < kWheelSpeedMinDtSec) {
    return {false, 0.0f, 0.0f, 0.0f, state.filteredCps};
  }
  // 장시간 단절 뒤에는 기준점을 현재 값으로 옮기고 필터를 비운다(스파이크 방지).
  if (dtSec > kWheelSpeedMaxDtSec) {
    state.prevEncL = encL;
    state.prevEncR = encR;
    state.filteredCps = 0.0f;
    return {false, 0.0f, 0.0f, 0.0f, 0.0f};
  }

  // 3. alpha 정규화: NaN이면 기본값, 음수면 필터 끔, 1에 가까우면 상한을 둔다.
  float a = alpha;
  if (!std::isfinite(a)) {
    a = kWheelSpeedDefaultAlpha;
  } else if (a < 0.0f) {
    a = 0.0f;
  } else if (a > 0.999f) {
    a = 0.999f;
  }

  // 4. 오버플로 없는 차분: uint32 연산으로 빼서 int32 범위를 넘어가는 래핑도 맞게 센다.
  const int32_t dL =
      static_cast<int32_t>(static_cast<uint32_t>(encL) - static_cast<uint32_t>(state.prevEncL));
  const int32_t dR =
      static_cast<int32_t>(static_cast<uint32_t>(encR) - static_cast<uint32_t>(state.prevEncR));
  state.prevEncL = encL;
  state.prevEncR = encR;

  // 5. 속도(cps)와 EMA.
  const float rawLeftCps = static_cast<float>(dL) / dtSec;
  const float rawRightCps = static_cast<float>(dR) / dtSec;
  const float rawAvgCps = 0.5f * (rawLeftCps + rawRightCps);
  state.filteredCps = a * state.filteredCps + (1.0f - a) * rawAvgCps;

  return {true, rawLeftCps, rawRightCps, rawAvgCps, state.filteredCps};
}
