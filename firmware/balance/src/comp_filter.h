#pragma once

// 상보 필터 한 걸음(SCRUM-351).
//
//   θ ← α · (θ + ω · Δt) + (1 − α) · θ_acc
//
// prevDeg       직전 필터 각도(도). NAN이면 아직 시작 전이라 가속도 각도로 시작한다.
// rateDegPerSec 오프셋을 뺀 자이로 회전 속도(도/초), 부호는 가속도 각도와 같은 방향.
// dtSec         직전 샘플부터 지난 시간(초).
// accelDeg      가속도로 구한 각도(도). NAN이면 이번 걸음은 자이로로만 이어 간다.
// alpha         자이로 예측을 믿는 비율(0~1). 0.98이면 100Hz에서 시간 상수 약 0.5초.
float compFilterStep(float prevDeg, float rateDegPerSec, float dtSec, float accelDeg,
                     float alpha);
