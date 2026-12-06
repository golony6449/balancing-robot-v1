#include "telemetry_queue.h"

#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>

namespace {

TelemetrySample buffer[kTelemetryQueueCapacity];
size_t head = 0;   // 다음에 쓸 위치
size_t tail = 0;   // 다음에 읽을 위치
size_t count = 0;  // 현재 쌓인 개수
uint32_t dropped = 0;

// 헤드·테일·개수 복사만 수 us 안에 끝내는 짧은 임계구역용 스핀락.
portMUX_TYPE queueMux = portMUX_INITIALIZER_UNLOCKED;

}  // namespace

void telemetryQueueInit() {
  portENTER_CRITICAL(&queueMux);
  head = 0;
  tail = 0;
  count = 0;
  dropped = 0;
  portEXIT_CRITICAL(&queueMux);
}

// 가득 찬 상태면 가장 오래된 슬롯을 버리고 새 샘플을 넣는다(Drop-Oldest).
// 제어 태스크가 부르므로 대기·할당 없이 끝난다.
void telemetryQueuePush(const TelemetrySample& sample) {
  portENTER_CRITICAL(&queueMux);
  if (count == kTelemetryQueueCapacity) {
    tail = (tail + 1) % kTelemetryQueueCapacity;
    --count;
    ++dropped;
  }
  buffer[head] = sample;
  head = (head + 1) % kTelemetryQueueCapacity;
  ++count;
  portEXIT_CRITICAL(&queueMux);
}

bool telemetryQueuePop(TelemetrySample& out) {
  bool popped = false;
  portENTER_CRITICAL(&queueMux);
  if (count > 0) {
    out = buffer[tail];
    tail = (tail + 1) % kTelemetryQueueCapacity;
    --count;
    popped = true;
  }
  portEXIT_CRITICAL(&queueMux);
  return popped;
}

// 쌓인 샘플을 모두 버리고 버린 개수를 돌려준다. dropped 카운터는 건드리지 않는다
// (연결되지 않은 동안의 폐기는 호출자 netTask가 drop 통계에 더한다).
uint32_t telemetryQueueDrain() {
  uint32_t drained = 0;
  portENTER_CRITICAL(&queueMux);
  drained = static_cast<uint32_t>(count);
  tail = head;
  count = 0;
  portEXIT_CRITICAL(&queueMux);
  return drained;
}

TelemetryQueueStats telemetryQueueStats() {
  portENTER_CRITICAL(&queueMux);
  const TelemetryQueueStats stats = {dropped, static_cast<uint16_t>(count)};
  portEXIT_CRITICAL(&queueMux);
  return stats;
}
