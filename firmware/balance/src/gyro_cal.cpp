#include "gyro_cal.h"

// TODO(SCRUM-350): 사용자가 직접 작성한다.
// 세 축 샘플(count개)의 평균, 표준편차, 평균에서 가장 멀리 떨어진 거리를 구한다.
GyroStats computeGyroStats(const float* gx, const float* gy, const float* gz, int count) {
  (void)gx;
  (void)gy;
  (void)gz;
  GyroStats s = {};
  s.count = count;
  return s;
}

// TODO(SCRUM-350): 사용자가 직접 작성한다.
// 세 축 모두 kStillStdMax, kStillMaxDevMax, kOffsetAbsMax 기준을 만족하고
// 샘플이 kCalMinSamples 이상이면 true.
bool isStill(const GyroStats& s) {
  (void)s;
  return false;
}

const char* calSourceName(CalSource s) {
  switch (s) {
    case CalSource::Measured: return "measured";
    case CalSource::Stored: return "stored";
    case CalSource::None: return "none";
  }
  return "none";
}
