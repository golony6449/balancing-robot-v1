#include "shared_state.h"

#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <math.h>

namespace {

// 두 코어(제어 Core 1, 화면/관리 Core 0)가 함께 쓰는 상태를 보호하는 짧은 임계구역용 스핀락.
portMUX_TYPE stateMux = portMUX_INITIALIZER_UNLOCKED;

ControlSnapshot latestSnapshot = {};
JitterStats jitterStats = {};

}  // namespace

void sharedStateInit(CalSource cal) {
  portENTER_CRITICAL(&stateMux);
  latestSnapshot = {};
  latestSnapshot.tiltDeg = NAN;
  latestSnapshot.gyroDeg = 0.0f;
  latestSnapshot.filterDeg = NAN;
  latestSnapshot.motorOk = true;
  latestSnapshot.cal = cal;
  latestSnapshot.seq = 0;
  jitterReset(jitterStats);
  portEXIT_CRITICAL(&stateMux);
}

// 제어 태스크가 계산을 마친 스냅샷을 한 번에 복사한다(중간 상태를 읽히지 않는다).
void sharedPublishControl(const ControlSnapshot& snap) {
  portENTER_CRITICAL(&stateMux);
  latestSnapshot = snap;
  portEXIT_CRITICAL(&stateMux);
}

ControlSnapshot sharedReadControl() {
  portENTER_CRITICAL(&stateMux);
  const ControlSnapshot copy = latestSnapshot;
  portEXIT_CRITICAL(&stateMux);
  return copy;
}

void sharedRecordJitter(uint32_t dtUs) {
  portENTER_CRITICAL(&stateMux);
  jitterAdd(jitterStats, dtUs);
  portEXIT_CRITICAL(&stateMux);
}

JitterSummary sharedTakeJitterSummary() {
  portENTER_CRITICAL(&stateMux);
  const JitterSummary out = jitterFinish(jitterStats);
  portEXIT_CRITICAL(&stateMux);
  return out;
}
