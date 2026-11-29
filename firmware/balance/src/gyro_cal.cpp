#include "gyro_cal.h"

#include <math.h>
#include <string.h>

namespace {

// 한 축의 평균, 표준편차, 최대 편차를 구한다. n은 1 이상.
// 평균을 알아야 편차를 구할 수 있어 배열을 두 번 돈다.
void axisStats(const float* v, int n, float& mean, float& stdDev, float& maxDev) {
  // 1바퀴: 평균 = 합 / 개수. 가만히 있을 때 이 값이 곧 오프셋이다.
  float sum = 0.0f;
  for (int i = 0; i < n; ++i) {
    sum += v[i];
  }
  mean = sum / n;

  // 2바퀴: 각 샘플이 평균에서 떨어진 거리(편차)로
  //  - 제곱 합 → 표준편차(계속 흔들렸는지). 제곱해야 +와 -가 서로 지워지지 않는다.
  //  - 절댓값의 최댓값 → 최대 편차(한 번 툭 쳤는지).
  float sqSum = 0.0f;
  maxDev = 0.0f;
  for (int i = 0; i < n; ++i) {
    const float dev = v[i] - mean;
    sqSum += dev * dev;
    if (fabsf(dev) > maxDev) {
      maxDev = fabsf(dev);
    }
  }
  stdDev = sqrtf(sqSum / n);  // 제곱 평균의 루트 → 단위를 deg/s로 되돌린다
}

// 한 축이 "가만히 있었다" 기준을 어겼으면 그 종류(0 std, 1 maxdev, 2 mean), 모두 만족하면 -1
int axisFail(float mean, float stdDev, float maxDev, float stdMax, float maxDevMax) {
  if (!(stdDev < stdMax)) return 0;                // 계속 흔들렸다
  if (!(maxDev < maxDevMax)) return 1;             // 한 번 크게 튀었다
  if (!(fabsf(mean) < kOffsetAbsMax)) return 2;    // 오프셋 크기가 상식 밖
  return -1;
}

// [축][종류] → 시리얼에 찍을 이유
const char* const kFailReasons[3][3] = {
    {"gx_std", "gx_maxdev", "gx_mean"},
    {"gy_std", "gy_maxdev", "gy_mean"},
    {"gz_std", "gz_maxdev", "gz_mean"},
};

}  // namespace

// SCRUM-350: 세 축 샘플(count개)의 평균, 표준편차, 평균에서 가장 멀리 떨어진 거리를 구한다.
GyroStats computeGyroStats(const float* gx, const float* gy, const float* gz, int count) {
  GyroStats s = {};
  s.count = count;
  if (count <= 0) {
    return s;  // 샘플이 없으면 0으로 둔다(0으로 나누기 방지). isStill이 개수 기준으로 거른다.
  }
  axisStats(gx, count, s.meanX, s.stdX, s.maxDevX);
  axisStats(gy, count, s.meanY, s.stdY, s.maxDevY);
  axisStats(gz, count, s.meanZ, s.stdZ, s.maxDevZ);
  return s;
}

// 가만히 있지 않았다고 본 첫 번째 이유. 통과하면 "ok".
const char* stillFailReason(const GyroStats& s) {
  if (s.count < kCalMinSamples) return "count";  // 평균을 믿을 만큼 모이지 않았다
  // gy만 기준을 넉넉하게 둔다(gyro_cal.h 설명)
  const int fx = axisFail(s.meanX, s.stdX, s.maxDevX, kStillStdMax, kStillMaxDevMax);
  if (fx >= 0) return kFailReasons[0][fx];
  const int fy = axisFail(s.meanY, s.stdY, s.maxDevY, kStillStdMaxY, kStillMaxDevMaxY);
  if (fy >= 0) return kFailReasons[1][fy];
  const int fz = axisFail(s.meanZ, s.stdZ, s.maxDevZ, kStillStdMax, kStillMaxDevMax);
  if (fz >= 0) return kFailReasons[2][fz];
  return "ok";
}

// SCRUM-350: 샘플이 충분하고 세 축 모두 기준을 만족하면 true.
bool isStill(const GyroStats& s) {
  return strcmp(stillFailReason(s), "ok") == 0;
}

const char* calSourceName(CalSource s) {
  switch (s) {
    case CalSource::Measured: return "measured";
    case CalSource::Stored: return "stored";
    case CalSource::None: return "none";
  }
  return "none";
}
