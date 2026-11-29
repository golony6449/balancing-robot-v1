#include "gyro_cal.h"

#include <math.h>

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

// 한 축이 "가만히 있었다" 기준을 모두 만족하는지
bool axisStill(float mean, float stdDev, float maxDev) {
  return stdDev < kStillStdMax          // 계속 흔들리지 않았고
         && maxDev < kStillMaxDevMax    // 한 번도 크게 튀지 않았고
         && fabsf(mean) < kOffsetAbsMax;  // 오프셋 크기가 상식적인 범위
}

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

// SCRUM-350: 샘플이 충분하고 세 축 모두 기준을 만족하면 true.
bool isStill(const GyroStats& s) {
  return s.count >= kCalMinSamples                    // 평균을 믿을 만큼 모였고
         && axisStill(s.meanX, s.stdX, s.maxDevX)     // x축
         && axisStill(s.meanY, s.stdY, s.maxDevY)     // y축
         && axisStill(s.meanZ, s.stdZ, s.maxDevZ);    // z축
}

const char* calSourceName(CalSource s) {
  switch (s) {
    case CalSource::Measured: return "measured";
    case CalSource::Stored: return "stored";
    case CalSource::None: return "none";
  }
  return "none";
}
