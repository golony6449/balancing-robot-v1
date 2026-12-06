#include "telemetry_packet.h"

#include <math.h>
#include <stdio.h>

namespace {

// float 필드 하나를 %.2f 또는 nan으로 만든다. 무한대·NaN은 모두 nan으로 낸다.
void formatFloatField(float value, char* buf, size_t bufSize) {
  int n = 0;
  if (isnan(value) || isinf(value)) {
    n = snprintf(buf, bufSize, "nan");
  } else {
    n = snprintf(buf, bufSize, "%.2f", value);
  }
  // 버퍼가 모자라 잘렸다면 잘린 숫자 대신 nan을 쓴다(경계 안전).
  if (n < 0 || static_cast<size_t>(n) >= bufSize) {
    snprintf(buf, bufSize, "nan");
  }
}

}  // namespace

char telemetryModeCode(Mode mode) {
  switch (mode) {
    case Mode::Normal: return 'N';
    case Mode::Charging: return 'C';
    case Mode::Wired: return 'W';
  }
  return 'N';
}

size_t telemetryFormatBatch(char* out, size_t outSize, const char* deviceId, const char* bootId,
                            uint32_t pktSeq, const TelemetrySample* samples, size_t sampleCount) {
  if (out == nullptr || outSize == 0 || samples == nullptr || sampleCount == 0 ||
      sampleCount > kTelemetryMaxBatchSamples || deviceId == nullptr || bootId == nullptr) {
    return 0;
  }

  int n = snprintf(out, outSize, "#v1,%s,%s,%lu,-\n", deviceId, bootId, (unsigned long)pktSeq);
  if (n < 0 || static_cast<size_t>(n) >= outSize) {
    out[0] = '\0';
    return 0;
  }
  size_t used = static_cast<size_t>(n);

  for (size_t i = 0; i < sampleCount; ++i) {
    const TelemetrySample& s = samples[i];
    char tiltText[16];
    char gyroText[16];
    char filtText[16];
    char gxText[16];
    formatFloatField(s.tiltDeg, tiltText, sizeof(tiltText));
    formatFloatField(s.gyroDeg, gyroText, sizeof(gyroText));
    formatFloatField(s.filterDeg, filtText, sizeof(filtText));
    formatFloatField(s.gx, gxText, sizeof(gxText));

    const size_t remaining = outSize - used;
    n = snprintf(out + used, remaining, "%lu,%c,%s,%s,%s,%s,%d,%lu,%ld,%ld,%ld,%ld\n",
                 (unsigned long)s.tMs, s.mode, tiltText, gyroText, filtText, gxText, s.batteryLevel,
                 (unsigned long)s.jitterMaxUs, (long)s.encL, (long)s.encR, (long)s.motorL,
                 (long)s.motorR);
    if (n < 0 || static_cast<size_t>(n) >= remaining) {
      out[0] = '\0';
      return 0;
    }
    used += static_cast<size_t>(n);
    if (used > kTelemetryMaxPacketBytes) {
      out[0] = '\0';
      return 0;
    }
  }

  return used;
}
