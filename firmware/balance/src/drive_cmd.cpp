#include "drive_cmd.h"

#include <cmath>
#include <cstring>

#include "hmac_sha256.h"
#include "strict_number.h"

namespace {

constexpr const char* kDrivePrefix = "#drv1,";
constexpr size_t kDrivePrefixLen = 6;
constexpr const char* kAuthPrefix = "hmac256:";
constexpr size_t kAuthPrefixLen = 8;
constexpr size_t kExpectedAuthLen = kAuthPrefixLen + kSha256HexChars;
constexpr size_t kFieldCount = 7;

struct Slice {
  const char* ptr;
  size_t len;
};

bool sliceEquals(const Slice& s, const char* lit) {
  if (lit == nullptr) return false;
  const size_t n = strlen(lit);
  return s.len == n && memcmp(s.ptr, lit, n) == 0;
}

// 유한하지 않으면 0, 아니면 ±limit 안으로 자른다. -0은 +0으로 둔다.
float sanitizeClamp(float value, float limit) {
  if (!std::isfinite(value)) return 0.0f;
  if (value > limit) return limit;
  if (value < -limit) return -limit;
  return (value == 0.0f) ? 0.0f : value;
}

}  // namespace

DriveParseResult driveParseVerifiedCommand(const char* raw, size_t rawLen,
                                           const char* expectedDeviceId,
                                           const char* expectedBootId, const char* hmacKey,
                                           DriveCommand& out) {
  out = {};
  if (raw == nullptr || rawLen == 0) return DriveParseResult::Ignored;
  if (rawLen > kDriveMaxPacketBytes) return DriveParseResult::InvalidFormat;

  // 끝 '\n' 또는 '\r\n' 제거
  size_t len = rawLen;
  if (raw[len - 1] == '\n') {
    --len;
    if (len > 0 && raw[len - 1] == '\r') --len;
  }

  // #drv1, 접두사가 아니면 무시한다.
  if (len < kDrivePrefixLen || memcmp(raw, kDrivePrefix, kDrivePrefixLen) != 0) {
    return DriveParseResult::Ignored;
  }

  // 본문 안의 제어문자(중간 개행, NUL 포함) 거부
  for (size_t i = 0; i < len; ++i) {
    const unsigned char c = static_cast<unsigned char>(raw[i]);
    if (c < 0x20 || c == 0x7f) return DriveParseResult::InvalidFormat;
  }

  // 공유 키가 비어 있으면 모두 거부(fail-closed).
  if (hmacKey == nullptr || hmacKey[0] == '\0') return DriveParseResult::BadAuth;

  // 정확히 7개 필드(쉼표 6개)
  size_t commas[kFieldCount - 1];
  size_t commaCount = 0;
  for (size_t i = 0; i < len; ++i) {
    if (raw[i] == ',') {
      if (commaCount >= kFieldCount - 1) return DriveParseResult::InvalidFormat;
      commas[commaCount++] = i;
    }
  }
  if (commaCount != kFieldCount - 1) return DriveParseResult::InvalidFormat;

  Slice fields[kFieldCount];
  size_t start = 0;
  for (size_t i = 0; i < kFieldCount; ++i) {
    const size_t end = (i < kFieldCount - 1) ? commas[i] : len;
    fields[i] = {raw + start, end - start};
    if (fields[i].len == 0) return DriveParseResult::InvalidFormat;
    start = end + 1;
  }

  // 1) HMAC-SHA256 상수 시간 검증(세션·값 파싱보다 먼저). 서명 범위는 마지막 쉼표 앞까지.
  const Slice& auth = fields[6];
  if (auth.len != kExpectedAuthLen || memcmp(auth.ptr, kAuthPrefix, kAuthPrefixLen) != 0) {
    return DriveParseResult::BadAuth;
  }
  uint8_t digest[kSha256DigestBytes];
  char expectedHex[kSha256HexChars + 1];
  hmacSha256(reinterpret_cast<const uint8_t*>(hmacKey), strlen(hmacKey),
             reinterpret_cast<const uint8_t*>(raw), commas[kFieldCount - 2], digest);
  bytesToLowerHex(digest, sizeof(digest), expectedHex);
  if (!constantTimeEqual(reinterpret_cast<const uint8_t*>(auth.ptr + kAuthPrefixLen),
                         reinterpret_cast<const uint8_t*>(expectedHex), kSha256HexChars)) {
    return DriveParseResult::BadAuth;
  }

  // 2) 세션 결속(device_id, boot_id)
  if (!sliceEquals(fields[1], expectedDeviceId) || !sliceEquals(fields[2], expectedBootId)) {
    return DriveParseResult::BadSession;
  }

  // 3) seq(1 이상 uint32, 엄격한 10진)
  uint32_t seq = 0;
  if (!parseUint32Strict(fields[3].ptr, fields[3].len, seq) || seq == 0) {
    return DriveParseResult::InvalidFormat;
  }

  // 4) v_rps, w_dps(유한 10진 실수)
  float speed = 0.0f;
  float turn = 0.0f;
  if (!parseFiniteDecimalFloat(fields[4].ptr, fields[4].len, speed) ||
      !parseFiniteDecimalFloat(fields[5].ptr, fields[5].len, turn)) {
    return DriveParseResult::InvalidParam;
  }

  out.seq = seq;
  out.speedRps = speed;
  out.turnDps = turn;
  return DriveParseResult::Ok;
}

void driveSeqTrackerInit(DriveSeqTracker& t) { t.lastSeq = 0; }

bool driveSeqTrackerAccept(DriveSeqTracker& t, uint32_t seq) {
  if (seq == 0 || seq <= t.lastSeq) return false;
  t.lastSeq = seq;
  return true;
}

void driveStateInit(DriveState& s) {
  s.speedRps = 0.0f;
  s.turnDps = 0.0f;
  s.rxMs = 0;
  s.hasCmd = false;
  s.needNeutral = true;  // 부팅 직후에도 중립 명령을 먼저 받아야 움직인다
}

void driveStateOnCommand(DriveState& s, float speedRps, float turnDps, uint32_t rxMs) {
  s.speedRps = sanitizeClamp(speedRps, kDriveMaxSpeedRps);
  s.turnDps = sanitizeClamp(turnDps, kDriveMaxTurnDps);
  s.rxMs = rxMs;
  s.hasCmd = true;
  if (s.speedRps == 0.0f && s.turnDps == 0.0f) {
    s.needNeutral = false;
  }
}

DriveOutput driveStateStep(DriveState& s, uint32_t nowMs, bool gateAllow) {
  // 1) 게이트: 막히면 목표를 지우고 다음에는 중립부터 받게 한다.
  if (!gateAllow) {
    s.speedRps = 0.0f;
    s.turnDps = 0.0f;
    s.needNeutral = true;
    return {0.0f, 0.0f, DriveReason::Gate};
  }

  // 2) 재무장: 키를 누른 채 시작하거나 래치가 풀렸을 때 갑자기 튀어 나가지 않게 한다.
  if (s.needNeutral) {
    return {0.0f, 0.0f, DriveReason::Rearm};
  }

  // 3) 데드맨. 부호 없는 뺄셈이라 millis 넘침에도 맞다. 명령 시각은 netTask(Core 0)가 찍으므로
  //    제어 태스크 시각보다 조금 뒤일 수 있다. 그 차이가 임대 시간 안(음수 300ms 이내)이면
  //    방금 받은 것으로 보고, 그보다 크면 오래된 것으로 본다.
  if (!s.hasCmd) {
    return {0.0f, 0.0f, DriveReason::Idle};
  }
  const uint32_t age = nowMs - s.rxMs;
  const bool fromFuture = age >= static_cast<uint32_t>(0u - kDriveLeaseMs);
  if (!fromFuture && age > kDriveLeaseMs) {
    s.speedRps = 0.0f;  // 늦은 패킷 없이 되살아나지 않게 지운다
    s.turnDps = 0.0f;
    return {0.0f, 0.0f, DriveReason::Lease};
  }

  // 4) 활성
  return {s.speedRps, s.turnDps, DriveReason::Active};
}

const char* driveReasonName(DriveReason reason) {
  switch (reason) {
    case DriveReason::Idle: return "idle";
    case DriveReason::Active: return "active";
    case DriveReason::Lease: return "lease";
    case DriveReason::Gate: return "gate";
    case DriveReason::Rearm: return "rearm";
  }
  return "idle";
}
