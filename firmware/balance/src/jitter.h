#pragma once
#include <stdint.h>

// 제어 주기 지터 계측(SCRUM-355). 하드웨어에 기대지 않는 순수 계산 모듈.
constexpr uint32_t kControlPeriodUs = 5000;
constexpr uint32_t kJitterOverThresholdUs = 5500;  // 목표 5000us + 500us 초과 기준

struct JitterSummary {
  uint32_t count;
  uint32_t minUs;
  uint32_t avgUs;
  uint32_t maxUs;
  uint32_t overCount;
};

struct JitterStats {
  uint32_t count;
  uint32_t minUs;
  uint32_t maxUs;
  uint64_t sumUs;
  uint32_t overCount;
};

void jitterReset(JitterStats& s);
void jitterAdd(JitterStats& s, uint32_t dtUs,
               uint32_t overThresholdUs = kJitterOverThresholdUs);
JitterSummary jitterFinish(JitterStats& s);
