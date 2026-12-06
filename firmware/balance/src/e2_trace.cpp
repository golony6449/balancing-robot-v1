#include "e2_trace.h"

#include <Arduino.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <string.h>

namespace {

// Core 0만 쓰고 Core 1이 읽는 단계 시각
volatile uint32_t drawStartUs = 0;
volatile uint32_t pushStartUs = 0;
volatile uint32_t pushEndUs = 0;
volatile uint32_t battStartUs = 0;
volatile uint32_t battEndUs = 0;

// Core 0만 읽고 쓰는 구간 길이 최댓값(1초마다 초기화)
uint32_t drawMaxUs = 0;
uint32_t pushMaxUs = 0;
uint32_t battMaxUs = 0;

enum Cls : uint8_t { kDraw = 0, kPush = 1, kBatt = 2, kNone = 3 };
const char* const kClsName[4] = {"draw", "push", "batt", "none"};

struct LateEvt {
  int32_t lateUs;     // 원래 시각보다 늦은 정도
  int32_t offDrawUs;  // 원래 시각 - 마지막 그리기 시작 시각
  uint8_t cls;
};

constexpr int kMaxEvts = 16;

// 아래는 두 코어가 함께 쓰므로 mux로 보호한다.
portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
LateEvt evts[kMaxEvts];
int evtCount = 0;
uint32_t evtDropped = 0;
uint32_t clsCount[4] = {0, 0, 0, 0};
uint32_t i2cWaitMaxUs = 0;
uint32_t busyMaxUs = 0;

// t가 [start, end) 안에 있는지. end가 start보다 앞이면(구간 진행 중) 지금까지로 본다.
bool inWindow(uint32_t t, uint32_t start, uint32_t end, uint32_t nowUs) {
  const uint32_t e = static_cast<int32_t>(end - start) >= 0 ? end : nowUs;
  return static_cast<int32_t>(t - start) >= 0 && static_cast<int32_t>(e - t) > 0;
}

}  // namespace

void e2MarkDrawStart() { drawStartUs = micros(); }

void e2MarkPushStart() {
  const uint32_t t = micros();
  pushStartUs = t;
  const uint32_t d = t - drawStartUs;
  if (d > drawMaxUs) drawMaxUs = d;
}

void e2MarkPushEnd() {
  const uint32_t t = micros();
  pushEndUs = t;
  const uint32_t d = t - pushStartUs;
  if (d > pushMaxUs) pushMaxUs = d;
}

void e2MarkBattStart() { battStartUs = micros(); }

void e2MarkBattEnd() {
  const uint32_t t = micros();
  battEndUs = t;
  const uint32_t d = t - battStartUs;
  if (d > battMaxUs) battMaxUs = d;
}

void e2OnControlTick(uint32_t expectedUs, uint32_t nowUs) {
  const int32_t late = static_cast<int32_t>(nowUs - expectedUs);
  if (late < 500) return;  // 1틱 놓침(약 1000us)만 본다

  const uint32_t ds = drawStartUs, ps = pushStartUs, pe = pushEndUs;
  const uint32_t bs = battStartUs, be = battEndUs;
  uint8_t cls = kNone;
  if (inWindow(expectedUs, ds, ps, nowUs)) {
    cls = kDraw;
  } else if (inWindow(expectedUs, ps, pe, nowUs)) {
    cls = kPush;
  } else if (inWindow(expectedUs, bs, be, nowUs)) {
    cls = kBatt;
  }
  const LateEvt evt = {late, static_cast<int32_t>(expectedUs - ds), cls};

  portENTER_CRITICAL(&mux);
  ++clsCount[cls];
  if (evtCount < kMaxEvts) {
    evts[evtCount++] = evt;
  } else {
    ++evtDropped;
  }
  portEXIT_CRITICAL(&mux);
}

void e2RecordI2cWait(uint32_t waitUs) {
  portENTER_CRITICAL(&mux);
  if (waitUs > i2cWaitMaxUs) i2cWaitMaxUs = waitUs;
  portEXIT_CRITICAL(&mux);
}

void e2RecordBusy(uint32_t busyUs) {
  portENTER_CRITICAL(&mux);
  if (busyUs > busyMaxUs) busyMaxUs = busyUs;
  portEXIT_CRITICAL(&mux);
}

void e2PrintSecond() {
  LateEvt local[kMaxEvts];
  uint32_t c[4];
  int n;
  uint32_t dropped, i2cWait, busy;

  portENTER_CRITICAL(&mux);
  n = evtCount;
  memcpy(local, evts, sizeof(LateEvt) * n);
  memcpy(c, clsCount, sizeof(c));
  dropped = evtDropped;
  i2cWait = i2cWaitMaxUs;
  busy = busyMaxUs;
  evtCount = 0;
  memset(clsCount, 0, sizeof(clsCount));
  evtDropped = 0;
  i2cWaitMaxUs = 0;
  busyMaxUs = 0;
  portEXIT_CRITICAL(&mux);

  Serial.printf(
      "e2: late=%lu draw=%lu push=%lu batt=%lu none=%lu drop=%lu draw_us=%lu push_us=%lu "
      "batt_us=%lu i2c_wait_max_us=%lu busy_max_us=%lu\n",
      (unsigned long)(c[0] + c[1] + c[2] + c[3]), (unsigned long)c[0], (unsigned long)c[1],
      (unsigned long)c[2], (unsigned long)c[3], (unsigned long)dropped,
      (unsigned long)drawMaxUs, (unsigned long)pushMaxUs, (unsigned long)battMaxUs,
      (unsigned long)i2cWait, (unsigned long)busy);
  for (int i = 0; i < n; ++i) {
    Serial.printf("e2late: late_us=%ld cls=%s off_draw_us=%ld\n", (long)local[i].lateUs,
                  kClsName[local[i].cls], (long)local[i].offDrawUs);
  }
  drawMaxUs = 0;
  pushMaxUs = 0;
  battMaxUs = 0;
}
