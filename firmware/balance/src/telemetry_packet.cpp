#include "telemetry_packet.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

#include "hmac_sha256.h"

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
                            uint32_t pktSeq, const TelemetrySample* samples, size_t sampleCount,
                            const char* hmacKey) {
  if (out == nullptr || outSize == 0) {
    return 0;
  }
  if (samples == nullptr || sampleCount == 0 || sampleCount > kTelemetryMaxBatchSamples ||
      deviceId == nullptr || bootId == nullptr) {
    out[0] = '\0';
    return 0;
  }

  const size_t deviceIdLen = strlen(deviceId);
  const size_t bootIdLen = strlen(bootId);
  if (deviceIdLen > kTelemetryMaxPacketBytes || bootIdLen > kTelemetryMaxPacketBytes) {
    out[0] = '\0';
    return 0;
  }

  char seqBuf[16];
  const int seqWritten = snprintf(seqBuf, sizeof(seqBuf), "%lu", (unsigned long)pktSeq);
  if (seqWritten <= 0 || static_cast<size_t>(seqWritten) >= sizeof(seqBuf)) {
    out[0] = '\0';
    return 0;
  }
  const size_t seqLen = static_cast<size_t>(seqWritten);

  // 샘플 1~5줄을 먼저 고정 버퍼에 조립해 서명 입력과 전송 패킷에서 그대로 재사용한다.
  // 14열 최악값(실수 열 15자, 정수 열 최소값) 5줄도 담도록 패킷 상한만큼 잡는다(SCRUM-438).
  char samplesBuf[kTelemetryMaxPacketBytes];
  size_t samplesLen = 0;
  for (size_t i = 0; i < sampleCount; ++i) {
    const TelemetrySample& s = samples[i];
    char tiltText[16];
    char gyroText[16];
    char filtText[16];
    char gxText[16];
    char drvVText[16];
    char drvWText[16];
    formatFloatField(s.tiltDeg, tiltText, sizeof(tiltText));
    formatFloatField(s.gyroDeg, gyroText, sizeof(gyroText));
    formatFloatField(s.filterDeg, filtText, sizeof(filtText));
    formatFloatField(s.gx, gxText, sizeof(gxText));
    formatFloatField(s.drvV, drvVText, sizeof(drvVText));
    formatFloatField(s.drvW, drvWText, sizeof(drvWText));

    // 14열: t_ms,mode,tilt,gyro,filt,gx,bat,jitter_max_us,enc_l,enc_r,motor_l,motor_r,drv_v,drv_w
    const size_t remaining = sizeof(samplesBuf) - samplesLen;
    const int n = snprintf(samplesBuf + samplesLen, remaining,
                           "%lu,%c,%s,%s,%s,%s,%d,%lu,%ld,%ld,%ld,%ld,%s,%s\n", (unsigned long)s.tMs,
                           s.mode, tiltText, gyroText, filtText, gxText, s.batteryLevel,
                           (unsigned long)s.jitterMaxUs, (long)s.encL, (long)s.encR,
                           (long)s.motorL, (long)s.motorR, drvVText, drvWText);
    if (n <= 0 || static_cast<size_t>(n) >= remaining) {
      out[0] = '\0';
      return 0;
    }
    samplesLen += static_cast<size_t>(n);
  }

  const bool hasKey = (hmacKey != nullptr && hmacKey[0] != '\0');
  // 헤더 줄: "#v1," (4) + deviceId + "," (1) + bootId + "," (1) + seq + "," (1) + auth + "\n" (1)
  const size_t authLen = hasKey ? (8 + kSha256HexChars) : 1;
  const size_t totalLen = 4 + deviceIdLen + 1 + bootIdLen + 1 + seqLen + 1 + authLen + 1 + samplesLen;
  if (totalLen > kTelemetryMaxPacketBytes || totalLen >= outSize) {
    out[0] = '\0';
    return 0;
  }

  char hexDigest[kSha256HexChars + 1];
  if (hasKey) {
    // 정준 메시지: "#v1,<deviceId>,<bootId>,<pktSeq>\n<sample_1>\n...<sample_n>" (끝 개행 제외)
    HmacSha256Ctx hmacCtx;
    hmacSha256Init(hmacCtx, reinterpret_cast<const uint8_t*>(hmacKey), strlen(hmacKey));
    hmacSha256Update(hmacCtx, reinterpret_cast<const uint8_t*>("#v1,"), 4);
    hmacSha256Update(hmacCtx, reinterpret_cast<const uint8_t*>(deviceId), deviceIdLen);
    hmacSha256Update(hmacCtx, reinterpret_cast<const uint8_t*>(","), 1);
    hmacSha256Update(hmacCtx, reinterpret_cast<const uint8_t*>(bootId), bootIdLen);
    hmacSha256Update(hmacCtx, reinterpret_cast<const uint8_t*>(","), 1);
    hmacSha256Update(hmacCtx, reinterpret_cast<const uint8_t*>(seqBuf), seqLen);
    hmacSha256Update(hmacCtx, reinterpret_cast<const uint8_t*>("\n"), 1);
    hmacSha256Update(hmacCtx, reinterpret_cast<const uint8_t*>(samplesBuf), samplesLen - 1);

    uint8_t digest[kSha256DigestBytes];
    hmacSha256Final(hmacCtx, digest);
    bytesToLowerHex(digest, sizeof(digest), hexDigest);
  }

  size_t pos = 0;
  memcpy(out + pos, "#v1,", 4);
  pos += 4;
  memcpy(out + pos, deviceId, deviceIdLen);
  pos += deviceIdLen;
  out[pos++] = ',';
  memcpy(out + pos, bootId, bootIdLen);
  pos += bootIdLen;
  out[pos++] = ',';
  memcpy(out + pos, seqBuf, seqLen);
  pos += seqLen;
  out[pos++] = ',';
  if (hasKey) {
    memcpy(out + pos, "hmac256:", 8);
    pos += 8;
    memcpy(out + pos, hexDigest, kSha256HexChars);
    pos += kSha256HexChars;
  } else {
    out[pos++] = '-';
  }
  out[pos++] = '\n';
  memcpy(out + pos, samplesBuf, samplesLen);
  pos += samplesLen;
  out[pos] = '\0';

  return pos;
}
