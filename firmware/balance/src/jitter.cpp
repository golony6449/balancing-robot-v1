#include "jitter.h"

void jitterReset(JitterStats& s) {
  s.count = 0;
  s.minUs = UINT32_MAX;  // 첫 샘플이 무조건 min이 되도록 최댓값에서 시작한다
  s.maxUs = 0;
  s.sumUs = 0;
  s.overCount = 0;
}

void jitterAdd(JitterStats& s, uint32_t dtUs, uint32_t overThresholdUs) {
  ++s.count;
  s.sumUs += dtUs;
  if (dtUs < s.minUs) s.minUs = dtUs;
  if (dtUs > s.maxUs) s.maxUs = dtUs;
  if (dtUs > overThresholdUs) ++s.overCount;
}

JitterSummary jitterFinish(JitterStats& s) {
  JitterSummary out = {};
  if (s.count > 0) {
    out.count = s.count;
    out.minUs = s.minUs;
    out.avgUs = (uint32_t)(s.sumUs / s.count);
    out.maxUs = s.maxUs;
    out.overCount = s.overCount;
  }
  jitterReset(s);
  return out;
}
