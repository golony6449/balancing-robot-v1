#include "pid_protocol.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "hmac_sha256.h"

namespace {

constexpr const char* kCmdPrefix = "#cmd1,";
constexpr size_t kCmdPrefixLen = 6;
constexpr const char* kAuthPrefix = "hmac256:";
constexpr size_t kAuthPrefixLen = 8;
constexpr size_t kExpectedAuthLen = kAuthPrefixLen + kSha256HexChars;
constexpr size_t kAckSuffixLen = 1 + kExpectedAuthLen + 1;  // ',' + auth + '\n'

struct Slice {
  const char* ptr;
  size_t len;
};

bool sliceEquals(const Slice& s, const char* lit) {
  if (lit == nullptr) return false;
  const size_t n = strlen(lit);
  return s.len == n && memcmp(s.ptr, lit, n) == 0;
}

bool parseUint32Strict(const Slice& s, uint32_t& out) {
  if (s.len == 0 || s.len > 10) return false;
  uint64_t acc = 0;
  for (size_t i = 0; i < s.len; ++i) {
    const char c = s.ptr[i];
    if (c < '0' || c > '9') return false;
    acc = acc * 10u + static_cast<uint64_t>(c - '0');
    if (acc > 0xFFFFFFFFull) return false;
  }
  out = static_cast<uint32_t>(acc);
  return true;
}

// 유한 10진 실수만 엄격히 허용한다(선행·후행 공백, 16진수 0x, nan/inf, 꼬리 문자 거부).
bool parseFiniteDecimalFloat(const Slice& s, float& out) {
  if (s.len == 0 || s.len >= 64) return false;

  const char first = s.ptr[0];
  if (!((first >= '0' && first <= '9') || first == '+' || first == '-' || first == '.')) {
    return false;
  }

  // 16진 부동소수점(0x / 0X) 차단
  size_t numStart = (first == '+' || first == '-') ? 1 : 0;
  if (s.len - numStart >= 2 && s.ptr[numStart] == '0' &&
      (s.ptr[numStart + 1] == 'x' || s.ptr[numStart + 1] == 'X')) {
    return false;
  }

  bool hasDigit = false;
  for (size_t i = 0; i < s.len; ++i) {
    const char c = s.ptr[i];
    if (c >= '0' && c <= '9') {
      hasDigit = true;
    } else if (c != '.' && c != '+' && c != '-' && c != 'e' && c != 'E') {
      return false;
    }
  }
  if (!hasDigit) return false;

  char buf[64];
  memcpy(buf, s.ptr, s.len);
  buf[s.len] = '\0';

  char* endPtr = nullptr;
  const float val = strtof(buf, &endPtr);
  if (endPtr != buf + s.len || !std::isfinite(val)) {
    return false;
  }
  out = (val == 0.0f) ? 0.0f : val;
  return true;
}

// 단일 key=value 토큰을 패치에 반영한다. 구문/중복키/비정상 숫자는 false, 범위 초과는 outOfRange에 표시.
bool applyKeyValueToken(const Slice& token, PidPatch& patch, bool& outOfRange) {
  const char* eq = static_cast<const char*>(memchr(token.ptr, '=', token.len));
  if (eq == nullptr) return false;

  const Slice key = {token.ptr, static_cast<size_t>(eq - token.ptr)};
  const Slice val = {eq + 1, token.len - key.len - 1};
  if (key.len == 0 || val.len == 0) return false;

  // 값 안에 '='가 또 있으면 거부
  if (memchr(val.ptr, '=', val.len) != nullptr) return false;

  float parsed = 0.0f;
  if (!parseFiniteDecimalFloat(val, parsed)) return false;

  if (sliceEquals(key, "kp")) {
    if (patch.hasKp) return false;  // 중복 키 거부
    patch.hasKp = true;
    patch.kp = parsed;
    if (parsed < kPidKpMin || parsed > kPidKpMax) outOfRange = true;
    return true;
  }
  if (sliceEquals(key, "ki")) {
    if (patch.hasKi) return false;
    patch.hasKi = true;
    patch.ki = parsed;
    if (parsed < kPidKiMin || parsed > kPidKiMax) outOfRange = true;
    return true;
  }
  if (sliceEquals(key, "kd")) {
    if (patch.hasKd) return false;
    patch.hasKd = true;
    patch.kd = parsed;
    if (parsed < kPidKdMin || parsed > kPidKdMax) outOfRange = true;
    return true;
  }
  if (sliceEquals(key, "target_deg")) {
    if (patch.hasTargetDeg) return false;
    patch.hasTargetDeg = true;
    patch.targetDeg = parsed;
    if (parsed < kPidTargetDegMin || parsed > kPidTargetDegMax) outOfRange = true;
    return true;
  }
  if (sliceEquals(key, "vkp")) {
    if (patch.hasVkp) return false;
    patch.hasVkp = true;
    patch.vkp = parsed;
    if (parsed < kPidVkpMin || parsed > kPidVkpMax) outOfRange = true;
    return true;
  }
  if (sliceEquals(key, "vki")) {
    if (patch.hasVki) return false;
    patch.hasVki = true;
    patch.vki = parsed;
    if (parsed < kPidVkiMin || parsed > kPidVkiMax) outOfRange = true;
    return true;
  }
  return false;  // 알 수 없는 키 거부
}

bool isWhitespace(char c) { return c == ' ' || c == '\t' || c == '\r' || c == '\n'; }

Slice nextSpaceToken(const char*& cursor) {
  while (*cursor != '\0' && isWhitespace(*cursor)) {
    ++cursor;
  }
  const char* start = cursor;
  while (*cursor != '\0' && !isWhitespace(*cursor)) {
    ++cursor;
  }
  return {start, static_cast<size_t>(cursor - start)};
}

float normalizeZero(float value) { return (value == 0.0f) ? 0.0f : value; }

}  // namespace

void pidCmdTrackerInit(PidCmdTracker& tracker) {
  tracker.lastSeq = 0;
  tracker.lastOp = PidOp::Get;
  tracker.lastPayload[0] = '\0';
  tracker.lastOk = false;
  tracker.lastErr = PidError::None;
}

PidCmdDisposition pidCmdTrackerCheck(const PidCmdTracker& tracker, uint32_t seq, PidOp op,
                                     const char* rawPayload) {
  if (seq == 0) return PidCmdDisposition::Drop;
  if (seq > tracker.lastSeq) return PidCmdDisposition::Execute;
  if (seq == tracker.lastSeq) {
    const char* payload = (rawPayload != nullptr) ? rawPayload : "";
    if (op == tracker.lastOp && strcmp(payload, tracker.lastPayload) == 0) {
      return PidCmdDisposition::ReplayAck;
    }
  }
  return PidCmdDisposition::Drop;
}

void pidCmdTrackerRecord(PidCmdTracker& tracker, uint32_t seq, PidOp op, const char* rawPayload,
                         bool ok, PidError err) {
  tracker.lastSeq = seq;
  tracker.lastOp = op;
  if (rawPayload != nullptr) {
    strncpy(tracker.lastPayload, rawPayload, sizeof(tracker.lastPayload) - 1);
    tracker.lastPayload[sizeof(tracker.lastPayload) - 1] = '\0';
  } else {
    tracker.lastPayload[0] = '\0';
  }
  tracker.lastOk = ok;
  tracker.lastErr = err;
}

PidCmdParseResult pidParseVerifiedCommand(const char* raw, size_t rawLen,
                                          const char* expectedDeviceId, const char* expectedBootId,
                                          const char* hmacKey, PidCommand& out) {
  out = {};
  if (raw == nullptr || rawLen == 0) return PidCmdParseResult::Ignored;
  if (rawLen > kPidMaxPacketBytes) return PidCmdParseResult::InvalidFormat;

  // 끝 '\n' 또는 '\r\n' 제거
  size_t len = rawLen;
  if (len > 0 && raw[len - 1] == '\n') {
    --len;
    if (len > 0 && raw[len - 1] == '\r') {
      --len;
    }
  }

  // #cmd1, 접두사가 아니면 무시한다.
  if (len < kCmdPrefixLen || memcmp(raw, kCmdPrefix, kCmdPrefixLen) != 0) {
    return PidCmdParseResult::Ignored;
  }

  // 본문 안의 제어문자(중간 개행, NUL 포함) 거부
  for (size_t i = 0; i < len; ++i) {
    const unsigned char c = static_cast<unsigned char>(raw[i]);
    if (c < 0x20 || c == 0x7f) return PidCmdParseResult::InvalidFormat;
  }

  // 공유 키가 비어 있으면 모든 #cmd1을 즉시 거부(fail-closed).
  if (hmacKey == nullptr || hmacKey[0] == '\0') {
    return PidCmdParseResult::BadAuth;
  }

  // 정확히 7개 필드(쉼표 6개) 분리
  size_t commas[6];
  size_t commaCount = 0;
  for (size_t i = 0; i < len; ++i) {
    if (raw[i] == ',') {
      if (commaCount >= 6) return PidCmdParseResult::InvalidFormat;
      commas[commaCount++] = i;
    }
  }
  if (commaCount != 6) return PidCmdParseResult::InvalidFormat;

  const Slice fields[7] = {
      {raw, commas[0]},
      {raw + commas[0] + 1, commas[1] - commas[0] - 1},
      {raw + commas[1] + 1, commas[2] - commas[1] - 1},
      {raw + commas[2] + 1, commas[3] - commas[2] - 1},
      {raw + commas[3] + 1, commas[4] - commas[3] - 1},
      {raw + commas[4] + 1, commas[5] - commas[4] - 1},
      {raw + commas[5] + 1, len - commas[5] - 1},
  };
  for (size_t i = 0; i < 7; ++i) {
    if (fields[i].len == 0) return PidCmdParseResult::InvalidFormat;
  }

  // 1) HMAC-SHA256 상수 시간 검증(파싱·세션 검사보다 먼저 수행)
  const Slice& auth = fields[6];
  if (auth.len != kExpectedAuthLen || memcmp(auth.ptr, kAuthPrefix, kAuthPrefixLen) != 0) {
    return PidCmdParseResult::BadAuth;
  }
  uint8_t digest[kSha256DigestBytes];
  char expectedHex[kSha256HexChars + 1];
  hmacSha256(reinterpret_cast<const uint8_t*>(hmacKey), strlen(hmacKey),
             reinterpret_cast<const uint8_t*>(raw), commas[5], digest);
  bytesToLowerHex(digest, sizeof(digest), expectedHex);
  if (!constantTimeEqual(reinterpret_cast<const uint8_t*>(auth.ptr + kAuthPrefixLen),
                         reinterpret_cast<const uint8_t*>(expectedHex), kSha256HexChars)) {
    return PidCmdParseResult::BadAuth;
  }

  // 2) 세션 결속 검증(device_id, boot_id)
  if (!sliceEquals(fields[1], expectedDeviceId) || !sliceEquals(fields[2], expectedBootId)) {
    return PidCmdParseResult::BadSession;
  }

  // 3) cmd_seq(1 이상 uint32) 검증
  uint32_t seq = 0;
  if (!parseUint32Strict(fields[3], seq) || seq == 0) {
    return PidCmdParseResult::InvalidFormat;
  }

  // 서명·세션·순번 통과: 이후 오류가 나도 #ack1 회신에 쓸 cmdSeq·rawPayload를 먼저 기록한다.
  out.cmdSeq = seq;
  const Slice& payload = fields[5];
  if (payload.len >= sizeof(out.rawPayload)) {
    return PidCmdParseResult::InvalidParam;
  }
  memcpy(out.rawPayload, payload.ptr, payload.len);
  out.rawPayload[payload.len] = '\0';

  // 4) op 판별
  const Slice& opField = fields[4];
  if (sliceEquals(opField, "get")) {
    out.op = PidOp::Get;
  } else if (sliceEquals(opField, "set")) {
    out.op = PidOp::Set;
  } else if (sliceEquals(opField, "save")) {
    out.op = PidOp::Save;
  } else if (sliceEquals(opField, "reset")) {
    out.op = PidOp::Reset;
  } else {
    return PidCmdParseResult::UnknownOp;
  }

  // 5) payload 파싱
  if (out.op != PidOp::Set) {
    if (!sliceEquals(payload, "-")) {
      return PidCmdParseResult::InvalidParam;
    }
    return PidCmdParseResult::Ok;
  }

  // set 페이로드: 세미콜론(';') 구분 key=value 1~6개
  if (sliceEquals(payload, "-")) {
    return PidCmdParseResult::InvalidParam;
  }

  PidPatch patch = {};
  bool outOfRange = false;
  size_t pos = 0;
  size_t tokenCount = 0;
  while (pos <= payload.len) {
    size_t sep = pos;
    while (sep < payload.len && payload.ptr[sep] != ';') {
      ++sep;
    }
    const Slice token = {payload.ptr + pos, sep - pos};
    if (token.len == 0) {
      return PidCmdParseResult::InvalidParam;  // 빈 토큰(앞/뒤/연속 ';') 거부
    }
    if (!applyKeyValueToken(token, patch, outOfRange)) {
      return PidCmdParseResult::InvalidParam;
    }
    ++tokenCount;
    if (sep == payload.len) break;
    pos = sep + 1;
  }

  if (tokenCount == 0) return PidCmdParseResult::InvalidParam;
  if (outOfRange) return PidCmdParseResult::OutOfRange;

  out.patch = patch;
  return PidCmdParseResult::Ok;
}

size_t pidFormatAck(char* out, size_t outSize, const char* deviceId, const char* bootId,
                    uint32_t cmdSeq, bool ok, PidError err, uint32_t tMs, const PidParams& params,
                    const char* hmacKey) {
  if (out == nullptr || outSize == 0) return 0;
  out[0] = '\0';

  if (deviceId == nullptr || deviceId[0] == '\0' || bootId == nullptr || bootId[0] == '\0' ||
      hmacKey == nullptr || hmacKey[0] == '\0') {
    return 0;
  }

  const char* statusStr = ok ? "ok" : "err";
  const char* detailStr = ok ? "-" : pidErrorName(err);
  const int persistedInt = params.persisted ? 1 : 0;

  char canonBuf[kPidMaxPacketBytes];
  const int canonLenInt = snprintf(
      canonBuf, sizeof(canonBuf),
      "#ack1,%s,%s,%lu,%s,%s,%lu,%lu,%d,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f", deviceId, bootId,
      static_cast<unsigned long>(cmdSeq), statusStr, detailStr, static_cast<unsigned long>(tMs),
      static_cast<unsigned long>(params.revision), persistedInt,
      static_cast<double>(normalizeZero(params.kp)), static_cast<double>(normalizeZero(params.ki)),
      static_cast<double>(normalizeZero(params.kd)),
      static_cast<double>(normalizeZero(params.targetDeg)),
      static_cast<double>(normalizeZero(params.vkp)),
      static_cast<double>(normalizeZero(params.vki)));
  if (canonLenInt <= 0 || static_cast<size_t>(canonLenInt) >= sizeof(canonBuf)) {
    return 0;
  }

  const size_t canonLen = static_cast<size_t>(canonLenInt);
  const size_t totalLen = canonLen + kAckSuffixLen;
  if (totalLen > kPidMaxPacketBytes || totalLen + 1 > outSize) {
    return 0;
  }

  uint8_t digest[kSha256DigestBytes];
  char hex[kSha256HexChars + 1];
  hmacSha256(reinterpret_cast<const uint8_t*>(hmacKey), strlen(hmacKey),
             reinterpret_cast<const uint8_t*>(canonBuf), canonLen, digest);
  bytesToLowerHex(digest, sizeof(digest), hex);

  size_t pos = 0;
  memcpy(out + pos, canonBuf, canonLen);
  pos += canonLen;
  out[pos++] = ',';
  memcpy(out + pos, kAuthPrefix, kAuthPrefixLen);
  pos += kAuthPrefixLen;
  memcpy(out + pos, hex, kSha256HexChars);
  pos += kSha256HexChars;
  out[pos++] = '\n';
  out[pos] = '\0';
  return pos;
}

SerialPidParseResult pidParseSerialLine(const char* line, PidOp& opOut, PidPatch& patchOut) {
  opOut = PidOp::Get;
  patchOut = {};
  if (line == nullptr) return SerialPidParseResult::NotPid;

  const char* cursor = line;
  const Slice cmd = nextSpaceToken(cursor);
  if (!sliceEquals(cmd, "pid")) {
    return SerialPidParseResult::NotPid;
  }

  const Slice sub = nextSpaceToken(cursor);
  if (sub.len == 0) {
    return SerialPidParseResult::InvalidSyntax;
  }

  if (sliceEquals(sub, "get")) {
    if (nextSpaceToken(cursor).len != 0) return SerialPidParseResult::InvalidSyntax;
    opOut = PidOp::Get;
    return SerialPidParseResult::Ok;
  }
  if (sliceEquals(sub, "save")) {
    if (nextSpaceToken(cursor).len != 0) return SerialPidParseResult::InvalidSyntax;
    opOut = PidOp::Save;
    return SerialPidParseResult::Ok;
  }
  if (sliceEquals(sub, "reset")) {
    if (nextSpaceToken(cursor).len != 0) return SerialPidParseResult::InvalidSyntax;
    opOut = PidOp::Reset;
    return SerialPidParseResult::Ok;
  }
  if (!sliceEquals(sub, "set")) {
    return SerialPidParseResult::InvalidSyntax;
  }

  PidPatch patch = {};
  bool outOfRange = false;
  size_t tokenCount = 0;
  for (;;) {
    const Slice tok = nextSpaceToken(cursor);
    if (tok.len == 0) break;
    if (!applyKeyValueToken(tok, patch, outOfRange)) {
      return SerialPidParseResult::InvalidParam;
    }
    ++tokenCount;
  }

  if (tokenCount == 0) return SerialPidParseResult::InvalidSyntax;
  if (outOfRange) return SerialPidParseResult::OutOfRange;

  opOut = PidOp::Set;
  patchOut = patch;
  return SerialPidParseResult::Ok;
}
