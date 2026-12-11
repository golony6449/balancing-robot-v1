#include "speed_loop.h"

#include <cmath>

namespace {

float clampf(float value, float minVal, float maxVal) {
  if (value > maxVal) return maxVal;
  if (value < minVal) return minVal;
  return value;
}

float normalizeZero(float value) { return (value == 0.0f) ? 0.0f : value; }

}  // namespace

void speedLoopReset(SpeedLoopState& state) { state.posRev = 0.0f; }

SpeedLoopOutput speedLoopStep(SpeedLoopState& state, float vkp, float vki, float wheelSpeedCps,
                              float dtSec, float maxTiltDeg) {
  const SpeedLoopOutput zero = {0.0f, 0.0f, 0.0f, 0.0f};

  // 1. 비정상 입력: state를 1비트도 바꾸지 않고 전부 0을 돌려준다.
  if (!std::isfinite(vkp) || !std::isfinite(vki) || !std::isfinite(wheelSpeedCps) ||
      !std::isfinite(dtSec) || !std::isfinite(maxTiltDeg) || dtSec <= 0.0f ||
      maxTiltDeg <= 0.0f || vkp < 0.0f || vki < 0.0f) {
    return zero;
  }

  // 2. 정규화. dt는 장시간 지연에서 적분이 폭주하지 않게 자른다.
  const float speedRps = wheelSpeedCps / kSpeedLoopCountsPerRev;
  const float dt = (dtSec > kSpeedLoopMaxDtSec) ? kSpeedLoopMaxDtSec : dtSec;

  // 3. 비례항: 앞으로 달리면 목표 각도를 뒤(-)로 눕힌다.
  const float pDeg = -(vkp * speedRps);

  // 4. 위치 적분항과 조건부 안티와인드업.
  float iDeg = 0.0f;
  if (vki <= 0.0f) {
    // 적분 끄기: 잔여 위치를 즉시 소거해 다시 켰을 때 옛 값이 남지 않게 한다.
    state.posRev = 0.0f;
  } else {
    const float maxPosRev = maxTiltDeg / vki;
    state.posRev = clampf(state.posRev, -maxPosRev, maxPosRev);

    // 이미 출력이 포화이고 속도가 포화를 더 키우는 방향일 때만 적분을 멈춘다.
    // 반대(회복) 방향이면 정상 적분해 위치가 0으로 돌아온다.
    const float preTotal = pDeg - vki * state.posRev;
    const bool pushingLow = (preTotal <= -maxTiltDeg) && (speedRps > 0.0f);
    const bool pushingHigh = (preTotal >= maxTiltDeg) && (speedRps < 0.0f);
    if (!pushingLow && !pushingHigh) {
      state.posRev += speedRps * dt;
      state.posRev = clampf(state.posRev, -maxPosRev, maxPosRev);
    }
    iDeg = -(vki * state.posRev);
  }

  // 5. 최종 클램프와 -0.0 정규화.
  const float tiltOffsetDeg = normalizeZero(clampf(pDeg + iDeg, -maxTiltDeg, maxTiltDeg));
  return {speedRps, pDeg, iDeg, tiltOffsetDeg};
}
