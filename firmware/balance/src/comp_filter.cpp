#include "comp_filter.h"

#include <math.h>

float compFilterStep(float prevDeg, float rateDegPerSec, float dtSec, float accelDeg,
                     float alpha) {
  // 시작 전: 자이로는 "지금 몇 도"를 모르니 가속도 각도로 시작한다(없으면 NAN 그대로).
  if (isnan(prevDeg)) {
    return accelDeg;
  }

  // 자이로로 한 걸음 예측: 직전 각도 + 회전 속도 × 지난 시간
  const float predicted = prevDeg + rateDegPerSec * dtSec;

  // 가속도 각도를 못 구했으면(로봇이 옆으로 누움 등) 바로잡지 않고 예측만 쓴다.
  if (isnan(accelDeg)) {
    return predicted;
  }

  // 예측을 α만큼, 가속도 각도를 (1 − α)만큼 믿는다.
  return alpha * predicted + (1.0f - alpha) * accelDeg;
}
