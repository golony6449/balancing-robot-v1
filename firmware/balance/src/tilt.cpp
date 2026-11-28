#include "tilt.h"
#include <math.h>

// SCRUM-347: 가속도(G)로 앞뒤 기울기(도)를 구한다.
//
// 축(실측 2026-11-28):
//   똑바로 서면 az ≈ +1, 앞으로 눕히면 ay ≈ -1, 뒤로 눕히면 ay ≈ +1.
//   ax는 좌우 기울기 축이라 앞뒤 기울기에는 쓰지 않는다.
// 부호: 똑바로 서면 0, 앞으로 기울면 +, 뒤로 기울면 -.
//   앞으로 기울 때 ay가 음수가 되므로 ay의 부호를 뒤집어 쓴다.
float tiltFromAccel(float ax, float ay, float az) {
  (void)ax;

  // 중력이 y·z 평면에 거의 실리지 않으면(로봇이 옆으로 누움) 앞뒤 각도는 의미가 없다.
  constexpr float kMinG = 0.2f;
  if (sqrtf(ay * ay + az * az) < kMinG) {
    return NAN;
  }

  // atan2는 두 성분의 비율과 부호로 -180~180도 전체를 구분한다(라디안을 도로 바꾼다).
  return atan2f(-ay, az) * 180.0f / (float)M_PI;
}
