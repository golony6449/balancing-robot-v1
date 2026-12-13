// 조종 명령 #drv1 파서·순번·목표 상태(SCRUM-438) PC 단위 테스트. 실행: pio test -e native
#include <unity.h>

#include <cmath>
#include <cstdio>
#include <cstring>

#include "drive_cmd.h"
#include "hmac_sha256.h"

namespace {

constexpr const char* kFakeKey = "fake-test-key-438";
constexpr const char* kDev = "bala2-v1";
constexpr const char* kBoot = "a3f91c20";

// 정준 문자열(마지막 쉼표 앞까지)에 서명해 전체 패킷을 만든다. suffix는 끝에 붙일 문자열("\n" 등).
size_t sign(char* out, size_t outSize, const char* canonical, const char* key = kFakeKey,
            const char* suffix = "") {
  uint8_t digest[kSha256DigestBytes];
  char hex[kSha256HexChars + 1];
  hmacSha256(reinterpret_cast<const uint8_t*>(key), strlen(key),
             reinterpret_cast<const uint8_t*>(canonical), strlen(canonical), digest);
  bytesToLowerHex(digest, sizeof(digest), hex);
  const int n = snprintf(out, outSize, "%s,hmac256:%s%s", canonical, hex, suffix);
  return (n > 0 && static_cast<size_t>(n) < outSize) ? static_cast<size_t>(n) : 0;
}

DriveParseResult parse(const char* pkt, size_t len, DriveCommand& out,
                       const char* key = kFakeKey) {
  return driveParseVerifiedCommand(pkt, len, kDev, kBoot, key, out);
}

DriveParseResult parseCanonical(const char* canonical, DriveCommand& out) {
  char pkt[512];
  const size_t len = sign(pkt, sizeof(pkt), canonical);
  return parse(pkt, len, out);
}

void assertZeroed(const DriveCommand& c) {
  TEST_ASSERT_EQUAL_UINT32(0, c.seq);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, c.speedRps);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, c.turnDps);
}

}  // namespace

void setUp() {}

void tearDown() {}

// ---- 파서 ----

void test_parse_ok_with_and_without_newline() {
  const char* canon = "#drv1,bala2-v1,a3f91c20,7,0.25,-45.5";
  char pkt[256];
  DriveCommand c = {};

  size_t len = sign(pkt, sizeof(pkt), canon);
  TEST_ASSERT_EQUAL(DriveParseResult::Ok, parse(pkt, len, c));
  TEST_ASSERT_EQUAL_UINT32(7, c.seq);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.25f, c.speedRps);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -45.5f, c.turnDps);

  len = sign(pkt, sizeof(pkt), canon, kFakeKey, "\n");
  c = {};
  TEST_ASSERT_EQUAL(DriveParseResult::Ok, parse(pkt, len, c));
  TEST_ASSERT_EQUAL_UINT32(7, c.seq);

  len = sign(pkt, sizeof(pkt), canon, kFakeKey, "\r\n");
  c = {};
  TEST_ASSERT_EQUAL(DriveParseResult::Ok, parse(pkt, len, c));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -45.5f, c.turnDps);
}

void test_parse_out_of_range_values_are_not_rejected() {
  // 자르기는 목표 상태가 한다. 파서는 유한성만 본다.
  DriveCommand c = {};
  TEST_ASSERT_EQUAL(DriveParseResult::Ok,
                    parseCanonical("#drv1,bala2-v1,a3f91c20,1,5.0,-1000", c));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 5.0f, c.speedRps);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, -1000.0f, c.turnDps);
}

void test_parse_prefix_mismatch_ignored() {
  DriveCommand c = {};
  TEST_ASSERT_EQUAL(DriveParseResult::Ignored,
                    parseCanonical("#cmd1,bala2-v1,a3f91c20,1,0,0", c));
  TEST_ASSERT_EQUAL(DriveParseResult::Ignored,
                    parseCanonical("#drv2,bala2-v1,a3f91c20,1,0,0", c));
  TEST_ASSERT_EQUAL(DriveParseResult::Ignored, parse("#drv1", 5, c));
  TEST_ASSERT_EQUAL(DriveParseResult::Ignored, parse("", 0, c));
  TEST_ASSERT_EQUAL(DriveParseResult::Ignored, parse(nullptr, 10, c));
  assertZeroed(c);
}

void test_parse_empty_key_fail_closed() {
  char pkt[256];
  const size_t len = sign(pkt, sizeof(pkt), "#drv1,bala2-v1,a3f91c20,1,0,0");
  DriveCommand c = {};
  TEST_ASSERT_EQUAL(DriveParseResult::BadAuth, parse(pkt, len, c, ""));
  TEST_ASSERT_EQUAL(DriveParseResult::BadAuth, parse(pkt, len, c, nullptr));
  assertZeroed(c);

  // 빈 키로 서명한 패킷도 빈 키 로봇에서 통과하지 않는다.
  char pktEmpty[256];
  const size_t lenEmpty = sign(pktEmpty, sizeof(pktEmpty), "#drv1,bala2-v1,a3f91c20,1,0,0", "");
  TEST_ASSERT_EQUAL(DriveParseResult::BadAuth, parse(pktEmpty, lenEmpty, c, ""));
}

void test_parse_bad_signature() {
  char pkt[256];
  DriveCommand c = {};

  // 다른 키로 서명
  size_t len = sign(pkt, sizeof(pkt), "#drv1,bala2-v1,a3f91c20,1,0.1,0", "other-fake-key");
  TEST_ASSERT_EQUAL(DriveParseResult::BadAuth, parse(pkt, len, c));

  // 서명 뒤 본문 변조(값을 바꿈)
  len = sign(pkt, sizeof(pkt), "#drv1,bala2-v1,a3f91c20,1,0.1,0");
  pkt[strlen("#drv1,bala2-v1,a3f91c20,1,0.")] = '2';
  TEST_ASSERT_EQUAL(DriveParseResult::BadAuth, parse(pkt, len, c));

  // 대문자 hex 거부
  len = sign(pkt, sizeof(pkt), "#drv1,bala2-v1,a3f91c20,1,0.1,0");
  for (size_t i = len - kSha256HexChars; i < len; ++i) {
    if (pkt[i] >= 'a' && pkt[i] <= 'f') pkt[i] = static_cast<char>(pkt[i] - 'a' + 'A');
  }
  TEST_ASSERT_EQUAL(DriveParseResult::BadAuth, parse(pkt, len, c));

  // 서명 길이 틀림(한 글자 모자람)
  len = sign(pkt, sizeof(pkt), "#drv1,bala2-v1,a3f91c20,1,0.1,0");
  TEST_ASSERT_EQUAL(DriveParseResult::BadAuth, parse(pkt, len - 1, c));

  // 접두사 hmac256: 아님
  const char* noPrefix =
      "#drv1,bala2-v1,a3f91c20,1,0.1,0,"
      "sha256:0000000000000000000000000000000000000000000000000000000000000000x";
  TEST_ASSERT_EQUAL(DriveParseResult::BadAuth, parse(noPrefix, strlen(noPrefix), c));
  assertZeroed(c);
}

void test_parse_bad_session() {
  DriveCommand c = {};
  TEST_ASSERT_EQUAL(DriveParseResult::BadSession,
                    parseCanonical("#drv1,bala2-v2,a3f91c20,1,0,0", c));
  TEST_ASSERT_EQUAL(DriveParseResult::BadSession,
                    parseCanonical("#drv1,bala2-v1,deadbeef,1,0,0", c));
  TEST_ASSERT_EQUAL(DriveParseResult::BadSession,
                    parseCanonical("#drv1,bala2-v1,a3f91c2,1,0,0", c));
  assertZeroed(c);
}

void test_parse_field_count_and_empty_fields() {
  DriveCommand c = {};
  // 필드 6개(서명 포함): 정준 5필드 + 서명
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat,
                    parseCanonical("#drv1,bala2-v1,a3f91c20,1,0", c));
  // 필드 8개
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat,
                    parseCanonical("#drv1,bala2-v1,a3f91c20,1,0,0,0", c));
  // 빈 필드
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat,
                    parseCanonical("#drv1,bala2-v1,a3f91c20,,0,0", c));
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat,
                    parseCanonical("#drv1,bala2-v1,a3f91c20,1,,0", c));
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat,
                    parseCanonical("#drv1,bala2-v1,a3f91c20,1,0,", c));
  const char* emptyAuth = "#drv1,bala2-v1,a3f91c20,1,0,0,";
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat, parse(emptyAuth, strlen(emptyAuth), c));
  assertZeroed(c);
}

void test_parse_bad_seq() {
  DriveCommand c = {};
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat,
                    parseCanonical("#drv1,bala2-v1,a3f91c20,0,0,0", c));
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat,
                    parseCanonical("#drv1,bala2-v1,a3f91c20,-1,0,0", c));
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat,
                    parseCanonical("#drv1,bala2-v1,a3f91c20,+1,0,0", c));
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat,
                    parseCanonical("#drv1,bala2-v1,a3f91c20,12345678901,0,0", c));
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat,
                    parseCanonical("#drv1,bala2-v1,a3f91c20,4294967296,0,0", c));
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat,
                    parseCanonical("#drv1,bala2-v1,a3f91c20, 1,0,0", c));
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat,
                    parseCanonical("#drv1,bala2-v1,a3f91c20,1 ,0,0", c));
  assertZeroed(c);

  // 경계: uint32 최대값은 통과
  TEST_ASSERT_EQUAL(DriveParseResult::Ok,
                    parseCanonical("#drv1,bala2-v1,a3f91c20,4294967295,0,0", c));
  TEST_ASSERT_EQUAL_UINT32(4294967295u, c.seq);
}

void test_parse_bad_values() {
  const char* bad[] = {
      "#drv1,bala2-v1,a3f91c20,1,nan,0",    "#drv1,bala2-v1,a3f91c20,1,0,inf",
      "#drv1,bala2-v1,a3f91c20,1,-inf,0",   "#drv1,bala2-v1,a3f91c20,1,0x1p3,0",
      "#drv1,bala2-v1,a3f91c20,1,1.0abc,0", "#drv1,bala2-v1,a3f91c20,1, 0.1,0",
      "#drv1,bala2-v1,a3f91c20,1,0.1 ,0",   "#drv1,bala2-v1,a3f91c20,1,0,1e39",
      "#drv1,bala2-v1,a3f91c20,1,.,0",      "#drv1,bala2-v1,a3f91c20,1,0,-",
  };
  for (size_t i = 0; i < sizeof(bad) / sizeof(bad[0]); ++i) {
    DriveCommand c = {};
    char msg[96];
    snprintf(msg, sizeof(msg), "case %u: %s", static_cast<unsigned>(i), bad[i]);
    TEST_ASSERT_EQUAL_MESSAGE(DriveParseResult::InvalidParam, parseCanonical(bad[i], c), msg);
    assertZeroed(c);
  }
}

void test_parse_control_chars_rejected() {
  DriveCommand c = {};
  // 본문 중간 탭(서명은 맞게 만든다)
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat,
                    parseCanonical("#drv1,bala2-v1,a3f91c20,1,0\t,0", c));
  // 중간 개행
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat,
                    parseCanonical("#drv1,bala2-v1,a3f91c20,1,0\n,0", c));
  // DEL
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat,
                    parseCanonical("#drv1,bala2-v1,a3f91c20,1,0\x7f,0", c));

  // 중간 NUL
  char pkt[256];
  const size_t len = sign(pkt, sizeof(pkt), "#drv1,bala2-v1,a3f91c20,1,0,0");
  pkt[10] = '\0';
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat, parse(pkt, len, c));

  // 끝 '\r'만 단독(개행 없이)
  char pktCr[256];
  const size_t lenCr = sign(pktCr, sizeof(pktCr), "#drv1,bala2-v1,a3f91c20,1,0,0", kFakeKey, "\r");
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat, parse(pktCr, lenCr, c));

  // 끝 개행 두 개
  char pktNn[256];
  const size_t lenNn =
      sign(pktNn, sizeof(pktNn), "#drv1,bala2-v1,a3f91c20,1,0,0", kFakeKey, "\n\n");
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat, parse(pktNn, lenNn, c));
  assertZeroed(c);
}

void test_parse_length_limit() {
  // 서명 72바이트 + 쉼표 1 = 73바이트. 정준 55바이트면 128바이트 정확히, 56이면 129바이트.
  char canon[128];
  DriveCommand c = {};
  char pkt[256];

  // 정확히 128바이트: 통과
  snprintf(canon, sizeof(canon), "#drv1,bala2-v1,a3f91c20,1,0.%0*d,0", 55 - 30, 0);
  TEST_ASSERT_EQUAL_UINT32(55, strlen(canon));
  size_t len = sign(pkt, sizeof(pkt), canon);
  TEST_ASSERT_EQUAL_UINT32(128, len);
  TEST_ASSERT_EQUAL(DriveParseResult::Ok, parse(pkt, len, c));

  // 128바이트 + 끝 '\n' = 129바이트: 길이 상한(수신 바이트 기준)으로 거부
  len = sign(pkt, sizeof(pkt), canon, kFakeKey, "\n");
  TEST_ASSERT_EQUAL_UINT32(129, len);
  c = {};
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat, parse(pkt, len, c));
  assertZeroed(c);

  // 129바이트 본문: 거부
  snprintf(canon, sizeof(canon), "#drv1,bala2-v1,a3f91c20,1,0.%0*d,0", 56 - 30, 0);
  len = sign(pkt, sizeof(pkt), canon);
  TEST_ASSERT_EQUAL_UINT32(129, len);
  TEST_ASSERT_EQUAL(DriveParseResult::InvalidFormat, parse(pkt, len, c));
  assertZeroed(c);
}

// ---- 순번 ----

void test_seq_tracker() {
  DriveSeqTracker t;
  driveSeqTrackerInit(t);
  TEST_ASSERT_FALSE(driveSeqTrackerAccept(t, 0));
  TEST_ASSERT_TRUE(driveSeqTrackerAccept(t, 1));
  TEST_ASSERT_FALSE(driveSeqTrackerAccept(t, 1));  // 같은 값
  TEST_ASSERT_TRUE(driveSeqTrackerAccept(t, 2));
  TEST_ASSERT_TRUE(driveSeqTrackerAccept(t, 10));  // 건너뛰기 허용
  TEST_ASSERT_FALSE(driveSeqTrackerAccept(t, 9));  // 작은 값(지연 패킷)
  TEST_ASSERT_FALSE(driveSeqTrackerAccept(t, 0));
  TEST_ASSERT_EQUAL_UINT32(10, t.lastSeq);
  TEST_ASSERT_TRUE(driveSeqTrackerAccept(t, 0xFFFFFFFFu));
  TEST_ASSERT_FALSE(driveSeqTrackerAccept(t, 0xFFFFFFFFu));
}

// ---- 목표 상태 ----

void assertOut(const DriveOutput& o, float v, float w, DriveReason r) {
  TEST_ASSERT_EQUAL(static_cast<int>(r), static_cast<int>(o.reason));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, v, o.speedRps);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, w, o.turnDps);
}

void test_state_boot_is_rearm() {
  DriveState s;
  driveStateInit(s);
  TEST_ASSERT_TRUE(s.needNeutral);
  TEST_ASSERT_FALSE(s.hasCmd);
  assertOut(driveStateStep(s, 1000, true), 0, 0, DriveReason::Rearm);

  // 중립 전 움직임 명령은 따르지 않는다(키를 누른 채 시작).
  driveStateOnCommand(s, 0.2f, 30.0f, 1000);
  assertOut(driveStateStep(s, 1001, true), 0, 0, DriveReason::Rearm);
}

void test_state_neutral_then_active() {
  DriveState s;
  driveStateInit(s);
  driveStateOnCommand(s, 0.0f, 0.0f, 100);
  TEST_ASSERT_FALSE(s.needNeutral);
  assertOut(driveStateStep(s, 100, true), 0, 0, DriveReason::Active);

  driveStateOnCommand(s, 0.2f, -30.0f, 150);
  assertOut(driveStateStep(s, 155, true), 0.2f, -30.0f, DriveReason::Active);
}

void test_state_clamp() {
  DriveState s;
  driveStateInit(s);
  driveStateOnCommand(s, 0.0f, 0.0f, 0);

  driveStateOnCommand(s, 0.5f, 200.0f, 10);
  assertOut(driveStateStep(s, 10, true), 0.3f, 90.0f, DriveReason::Active);
  driveStateOnCommand(s, -0.5f, -200.0f, 20);
  assertOut(driveStateStep(s, 20, true), -0.3f, -90.0f, DriveReason::Active);
  // 경계값은 그대로
  driveStateOnCommand(s, kDriveMaxSpeedRps, -kDriveMaxTurnDps, 30);
  assertOut(driveStateStep(s, 30, true), 0.3f, -90.0f, DriveReason::Active);
}

void test_state_lease_boundary_and_clear() {
  DriveState s;
  driveStateInit(s);
  driveStateOnCommand(s, 0.0f, 0.0f, 1000);
  driveStateOnCommand(s, 0.1f, 10.0f, 1000);

  // 정확히 300ms는 유지, 301ms는 만료
  assertOut(driveStateStep(s, 1300, true), 0.1f, 10.0f, DriveReason::Active);
  assertOut(driveStateStep(s, 1301, true), 0, 0, DriveReason::Lease);

  // 만료 뒤 목표가 지워졌다(시각이 되돌아가는 일은 없지만, 지운 것을 직접 확인한다).
  TEST_ASSERT_EQUAL_FLOAT(0.0f, s.speedRps);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, s.turnDps);
  assertOut(driveStateStep(s, 1302, true), 0, 0, DriveReason::Lease);

  // 만료 뒤 새 명령은 중립 없이 바로 따른다(중립 요구는 게이트가 막혔을 때만).
  driveStateOnCommand(s, -0.1f, 0.0f, 2000);
  assertOut(driveStateStep(s, 2010, true), -0.1f, 0.0f, DriveReason::Active);
}

void test_state_gate_blocks_and_requires_neutral() {
  DriveState s;
  driveStateInit(s);
  driveStateOnCommand(s, 0.0f, 0.0f, 0);
  driveStateOnCommand(s, 0.2f, 45.0f, 10);
  assertOut(driveStateStep(s, 10, true), 0.2f, 45.0f, DriveReason::Active);

  // 게이트 막힘 → 0, Gate, 목표 지움, 중립 요구
  assertOut(driveStateStep(s, 15, false), 0, 0, DriveReason::Gate);
  TEST_ASSERT_TRUE(s.needNeutral);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, s.speedRps);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, s.turnDps);

  // 막힌 동안 들어온 움직임 명령도 따르지 않는다.
  driveStateOnCommand(s, 0.2f, 45.0f, 20);
  assertOut(driveStateStep(s, 20, false), 0, 0, DriveReason::Gate);

  // 게이트가 다시 열려도 중립 전에는 Rearm
  driveStateOnCommand(s, 0.2f, 45.0f, 30);
  assertOut(driveStateStep(s, 30, true), 0, 0, DriveReason::Rearm);

  // 회전만 0인 명령은 중립이 아니다.
  driveStateOnCommand(s, 0.0f, 10.0f, 40);
  assertOut(driveStateStep(s, 40, true), 0, 0, DriveReason::Rearm);

  // 중립을 받은 뒤에만 다시 따른다.
  driveStateOnCommand(s, 0.0f, 0.0f, 50);
  assertOut(driveStateStep(s, 50, true), 0, 0, DriveReason::Active);
  driveStateOnCommand(s, 0.1f, 0.0f, 60);
  assertOut(driveStateStep(s, 60, true), 0.1f, 0.0f, DriveReason::Active);
}

void test_state_gate_takes_priority_over_lease_and_rearm() {
  DriveState s;
  driveStateInit(s);
  assertOut(driveStateStep(s, 0, false), 0, 0, DriveReason::Gate);
  driveStateOnCommand(s, 0.0f, 0.0f, 0);
  assertOut(driveStateStep(s, 10000, false), 0, 0, DriveReason::Gate);
}

void test_state_millis_wraparound() {
  DriveState s;
  driveStateInit(s);
  driveStateOnCommand(s, 0.0f, 0.0f, 0xFFFFFF00u);
  driveStateOnCommand(s, 0.15f, -20.0f, 0xFFFFFF00u);
  // 경과 0x110 = 272ms → 유지
  assertOut(driveStateStep(s, 0x00000010u, true), 0.15f, -20.0f, DriveReason::Active);
  // 경과 0x100 + 45 = 301ms → 만료
  assertOut(driveStateStep(s, 0x0000002Du, true), 0, 0, DriveReason::Lease);
}

void test_state_rx_slightly_after_now_is_fresh() {
  // netTask(Core 0)가 찍은 수신 시각이 제어 태스크 시각보다 몇 ms 뒤인 경우
  DriveState s;
  driveStateInit(s);
  driveStateOnCommand(s, 0.0f, 0.0f, 1000);
  driveStateOnCommand(s, 0.1f, 0.0f, 1003);
  assertOut(driveStateStep(s, 1000, true), 0.1f, 0.0f, DriveReason::Active);
  // 임대 시간보다 훨씬 "미래"인 시각(= 오래된 것으로 넘친 값)은 만료로 본다.
  driveStateOnCommand(s, 0.1f, 0.0f, 5000);
  assertOut(driveStateStep(s, 1000, true), 0, 0, DriveReason::Lease);
}

void test_state_non_finite_input_is_zero() {
  DriveState s;
  driveStateInit(s);
  driveStateOnCommand(s, 0.0f, 0.0f, 0);
  driveStateOnCommand(s, NAN, INFINITY, 10);
  assertOut(driveStateStep(s, 10, true), 0, 0, DriveReason::Active);
  driveStateOnCommand(s, -INFINITY, 30.0f, 20);
  assertOut(driveStateStep(s, 20, true), 0, 30.0f, DriveReason::Active);
  driveStateOnCommand(s, 0.1f, NAN, 30);
  assertOut(driveStateStep(s, 30, true), 0.1f, 0, DriveReason::Active);
}

void test_reason_names() {
  TEST_ASSERT_EQUAL_STRING("idle", driveReasonName(DriveReason::Idle));
  TEST_ASSERT_EQUAL_STRING("active", driveReasonName(DriveReason::Active));
  TEST_ASSERT_EQUAL_STRING("lease", driveReasonName(DriveReason::Lease));
  TEST_ASSERT_EQUAL_STRING("gate", driveReasonName(DriveReason::Gate));
  TEST_ASSERT_EQUAL_STRING("rearm", driveReasonName(DriveReason::Rearm));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_parse_ok_with_and_without_newline);
  RUN_TEST(test_parse_out_of_range_values_are_not_rejected);
  RUN_TEST(test_parse_prefix_mismatch_ignored);
  RUN_TEST(test_parse_empty_key_fail_closed);
  RUN_TEST(test_parse_bad_signature);
  RUN_TEST(test_parse_bad_session);
  RUN_TEST(test_parse_field_count_and_empty_fields);
  RUN_TEST(test_parse_bad_seq);
  RUN_TEST(test_parse_bad_values);
  RUN_TEST(test_parse_control_chars_rejected);
  RUN_TEST(test_parse_length_limit);
  RUN_TEST(test_seq_tracker);
  RUN_TEST(test_state_boot_is_rearm);
  RUN_TEST(test_state_neutral_then_active);
  RUN_TEST(test_state_clamp);
  RUN_TEST(test_state_lease_boundary_and_clear);
  RUN_TEST(test_state_gate_blocks_and_requires_neutral);
  RUN_TEST(test_state_gate_takes_priority_over_lease_and_rearm);
  RUN_TEST(test_state_millis_wraparound);
  RUN_TEST(test_state_rx_slightly_after_now_is_fresh);
  RUN_TEST(test_state_non_finite_input_is_zero);
  RUN_TEST(test_reason_names);
  return UNITY_END();
}
