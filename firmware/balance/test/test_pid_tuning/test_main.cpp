// 실행 중 PID 파라미터 검증·양방향 UDP 프로토콜(#cmd1/#ack1)·시리얼 명령 파싱(SCRUM-363) PC 단위 테스트.
// 실행: pio test -e native
#include <unity.h>

#include <cmath>
#include <cstdio>
#include <cstring>

#include "hmac_sha256.h"
#include "pid_params.h"
#include "pid_protocol.h"

namespace {

constexpr const char* DUMMY_HMAC_KEY = "test-key-363";
constexpr const char* kTestDeviceId = "bala2-v1";
constexpr const char* kTestBootId = "a3f91c20";

// 테스트용 헬퍼: 정준 문자열에 DUMMY_HMAC_KEY로 서명한 전체 #cmd1 패킷을 만든다.
size_t signCmdForTest(char* out, size_t outSize, const char* canonical, const char* key) {
  uint8_t digest[kSha256DigestBytes];
  char hex[kSha256HexChars + 1];
  hmacSha256(reinterpret_cast<const uint8_t*>(key), strlen(key),
             reinterpret_cast<const uint8_t*>(canonical), strlen(canonical), digest);
  bytesToLowerHex(digest, sizeof(digest), hex);
  const int n = snprintf(out, outSize, "%s,hmac256:%s", canonical, hex);
  return (n > 0 && static_cast<size_t>(n) < outSize) ? static_cast<size_t>(n) : 0;
}

}  // namespace

void setUp() {}

void tearDown() {}

void test_default_and_bounds_validation() {
  const PidParams def = pidParamsDefault();
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, def.kp);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, def.ki);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, def.kd);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, def.targetDeg);
  TEST_ASSERT_EQUAL_UINT32(0, def.revision);
  TEST_ASSERT_FALSE(def.persisted);
  TEST_ASSERT_TRUE(pidParamsValuesValid(def));

  // 상하한 경계값 통과
  PidParams upper = {kPidKpMax, kPidKiMax, kPidKdMax, kPidTargetDegMax, 0, false};
  TEST_ASSERT_TRUE(pidParamsValuesValid(upper));
  PidParams lower = {kPidKpMin, kPidKiMin, kPidKdMin, kPidTargetDegMin, 0, false};
  TEST_ASSERT_TRUE(pidParamsValuesValid(lower));

  // 음수 kp/ki/kd 및 상한 초과 거부
  PidParams bad = def;
  bad.kp = -0.01f;
  TEST_ASSERT_FALSE(pidParamsValuesValid(bad));
  bad = def;
  bad.kp = 200.01f;
  TEST_ASSERT_FALSE(pidParamsValuesValid(bad));
  bad = def;
  bad.ki = -0.01f;
  TEST_ASSERT_FALSE(pidParamsValuesValid(bad));
  bad = def;
  bad.ki = 100.01f;
  TEST_ASSERT_FALSE(pidParamsValuesValid(bad));
  bad = def;
  bad.kd = -0.01f;
  TEST_ASSERT_FALSE(pidParamsValuesValid(bad));
  bad = def;
  bad.kd = 50.01f;
  TEST_ASSERT_FALSE(pidParamsValuesValid(bad));
  bad = def;
  bad.targetDeg = -10.01f;
  TEST_ASSERT_FALSE(pidParamsValuesValid(bad));
  bad = def;
  bad.targetDeg = 10.01f;
  TEST_ASSERT_FALSE(pidParamsValuesValid(bad));

  // NaN / Inf 거부
  bad = def;
  bad.kp = NAN;
  TEST_ASSERT_FALSE(pidParamsValuesValid(bad));
  bad = def;
  bad.ki = INFINITY;
  TEST_ASSERT_FALSE(pidParamsValuesValid(bad));
  bad = def;
  bad.kd = -INFINITY;
  TEST_ASSERT_FALSE(pidParamsValuesValid(bad));
  bad = def;
  bad.targetDeg = NAN;
  TEST_ASSERT_FALSE(pidParamsValuesValid(bad));

  // 오류 이름 문자열 매핑 확인
  TEST_ASSERT_EQUAL_STRING("-", pidErrorName(PidError::None));
  TEST_ASSERT_EQUAL_STRING("invalid_param", pidErrorName(PidError::InvalidParam));
  TEST_ASSERT_EQUAL_STRING("out_of_range", pidErrorName(PidError::OutOfRange));
  TEST_ASSERT_EQUAL_STRING("motors_running", pidErrorName(PidError::MotorsRunning));
  TEST_ASSERT_EQUAL_STRING("nvs_error", pidErrorName(PidError::NvsError));
  TEST_ASSERT_EQUAL_STRING("unknown_op", pidErrorName(PidError::UnknownOp));
}

void test_partial_patch_is_atomic_on_error() {
  PidParams cur = {5.0f, 0.2f, 0.3f, -0.5f, 3, true};

  // 앞 필드(kp)는 유효하지만 뒤 필드(kd)가 범위 초과: 전체 거부 및 기존 상태 완전 불변
  PidPatch badRange = {};
  badRange.hasKp = true;
  badRange.kp = 10.0f;
  badRange.hasKd = true;
  badRange.kd = 999.0f;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidError::OutOfRange),
                        static_cast<int>(pidParamsApplyPatch(cur, badRange)));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 5.0f, cur.kp);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.2f, cur.ki);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.3f, cur.kd);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.5f, cur.targetDeg);
  TEST_ASSERT_EQUAL_UINT32(3, cur.revision);
  TEST_ASSERT_TRUE(cur.persisted);

  // 빈 패치는 InvalidParam
  PidPatch emptyPatch = {};
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidError::InvalidParam),
                        static_cast<int>(pidParamsApplyPatch(cur, emptyPatch)));
  TEST_ASSERT_EQUAL_UINT32(3, cur.revision);
  TEST_ASSERT_TRUE(cur.persisted);

  // NaN 포함 패치는 InvalidParam
  PidPatch nanPatch = {};
  nanPatch.hasKp = true;
  nanPatch.kp = 10.0f;
  nanPatch.hasKi = true;
  nanPatch.ki = NAN;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidError::InvalidParam),
                        static_cast<int>(pidParamsApplyPatch(cur, nanPatch)));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 5.0f, cur.kp);
  TEST_ASSERT_EQUAL_UINT32(3, cur.revision);

  // 정상 부분 갱신: kp·targetDeg만 바뀌고 ki·kd 유지, revision 증가, persisted=false
  PidPatch okPatch = {};
  okPatch.hasKp = true;
  okPatch.kp = 12.5f;
  okPatch.hasTargetDeg = true;
  okPatch.targetDeg = 0.25f;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidError::None),
                        static_cast<int>(pidParamsApplyPatch(cur, okPatch)));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 12.5f, cur.kp);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.2f, cur.ki);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.3f, cur.kd);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.25f, cur.targetDeg);
  TEST_ASSERT_EQUAL_UINT32(4, cur.revision);
  TEST_ASSERT_FALSE(cur.persisted);

  // reset은 0으로 되돌리고 revision 증가, persisted=false
  cur.persisted = true;
  pidParamsReset(cur);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, cur.kp);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, cur.ki);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, cur.kd);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, cur.targetDeg);
  TEST_ASSERT_EQUAL_UINT32(5, cur.revision);
  TEST_ASSERT_FALSE(cur.persisted);
}

void test_parse_cmd_golden_vectors_set_and_save() {
  // 표본 1 (#cmd1 set, 끝 \n 포함 버전도 검증)
  const char* sample1 =
      "#cmd1,bala2-v1,a3f91c20,1,set,kp=12.5000;ki=0.1000;kd=0.4500;target_deg=-0.3000,"
      "hmac256:dab3f1d743a81d0db87c5258ff45ec598397cfbd95e3450cf9da36b5a56aee20\n";
  PidCommand cmd1 = {};
  const PidCmdParseResult r1 = pidParseVerifiedCommand(sample1, strlen(sample1), kTestDeviceId,
                                                       kTestBootId, DUMMY_HMAC_KEY, cmd1);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidCmdParseResult::Ok), static_cast<int>(r1));
  TEST_ASSERT_EQUAL_UINT32(1, cmd1.cmdSeq);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidOp::Set), static_cast<int>(cmd1.op));
  TEST_ASSERT_TRUE(cmd1.patch.hasKp);
  TEST_ASSERT_TRUE(cmd1.patch.hasKi);
  TEST_ASSERT_TRUE(cmd1.patch.hasKd);
  TEST_ASSERT_TRUE(cmd1.patch.hasTargetDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 12.5f, cmd1.patch.kp);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.1f, cmd1.patch.ki);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.45f, cmd1.patch.kd);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.3f, cmd1.patch.targetDeg);
  TEST_ASSERT_EQUAL_STRING("kp=12.5000;ki=0.1000;kd=0.4500;target_deg=-0.3000", cmd1.rawPayload);

  // 표본 2 (#cmd1 save, 개행 없음)
  const char* sample2 =
      "#cmd1,bala2-v1,a3f91c20,2,save,-,"
      "hmac256:733c66130beb21069f29d55c937f00a33ce9cd06c84f2e03e23b44e3ac63fa59";
  PidCommand cmd2 = {};
  const PidCmdParseResult r2 = pidParseVerifiedCommand(sample2, strlen(sample2), kTestDeviceId,
                                                       kTestBootId, DUMMY_HMAC_KEY, cmd2);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidCmdParseResult::Ok), static_cast<int>(r2));
  TEST_ASSERT_EQUAL_UINT32(2, cmd2.cmdSeq);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidOp::Save), static_cast<int>(cmd2.op));
  TEST_ASSERT_EQUAL_STRING("-", cmd2.rawPayload);
}

void test_parse_cmd_fail_closed_when_key_empty_or_wrong_hmac() {
  const char* sample2 =
      "#cmd1,bala2-v1,a3f91c20,2,save,-,"
      "hmac256:733c66130beb21069f29d55c937f00a33ce9cd06c84f2e03e23b44e3ac63fa59";
  PidCommand cmd = {};

  // 키가 nullptr 또는 빈 문자열이면 무조건 BadAuth (fail-closed)
  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(PidCmdParseResult::BadAuth),
      static_cast<int>(pidParseVerifiedCommand(sample2, strlen(sample2), kTestDeviceId, kTestBootId,
                                               nullptr, cmd)));
  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(PidCmdParseResult::BadAuth),
      static_cast<int>(pidParseVerifiedCommand(sample2, strlen(sample2), kTestDeviceId, kTestBootId,
                                               "", cmd)));

  // 서명 1글자 변조
  char tampered[256];
  strcpy(tampered, sample2);
  const size_t len = strlen(tampered);
  tampered[len - 1] = (tampered[len - 1] == '9') ? '8' : '9';
  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(PidCmdParseResult::BadAuth),
      static_cast<int>(pidParseVerifiedCommand(tampered, len, kTestDeviceId, kTestBootId,
                                               DUMMY_HMAC_KEY, cmd)));

  // 대문자 16진수 서명도 거부(소문자만 허용)
  strcpy(tampered, sample2);
  for (char* p = strstr(tampered, "hmac256:") + 8; *p != '\0'; ++p) {
    if (*p >= 'a' && *p <= 'f') *p = static_cast<char>(*p - 'a' + 'A');
  }
  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(PidCmdParseResult::BadAuth),
      static_cast<int>(pidParseVerifiedCommand(tampered, strlen(tampered), kTestDeviceId,
                                               kTestBootId, DUMMY_HMAC_KEY, cmd)));

  // #cmd1,이 아닌 패킷은 Ignored
  const char* other = "#v1,bala2-v1,a3f91c20,1,-";
  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(PidCmdParseResult::Ignored),
      static_cast<int>(pidParseVerifiedCommand(other, strlen(other), kTestDeviceId, kTestBootId,
                                               DUMMY_HMAC_KEY, cmd)));
}

void test_parse_cmd_rejects_wrong_device_or_boot_id_or_zero_seq() {
  char pkt[256];
  PidCommand cmd = {};

  // 다른 device_id (유효한 서명이어도 세션 불일치 거부)
  size_t len = signCmdForTest(pkt, sizeof(pkt), "#cmd1,other-bot,a3f91c20,1,get,-", DUMMY_HMAC_KEY);
  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(PidCmdParseResult::BadSession),
      static_cast<int>(pidParseVerifiedCommand(pkt, len, kTestDeviceId, kTestBootId, DUMMY_HMAC_KEY,
                                               cmd)));

  // 다른 boot_id (재부팅 전 패킷 재전송 차단)
  len = signCmdForTest(pkt, sizeof(pkt), "#cmd1,bala2-v1,deadbeef,1,get,-", DUMMY_HMAC_KEY);
  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(PidCmdParseResult::BadSession),
      static_cast<int>(pidParseVerifiedCommand(pkt, len, kTestDeviceId, kTestBootId, DUMMY_HMAC_KEY,
                                               cmd)));

  // cmd_seq == 0 거부
  len = signCmdForTest(pkt, sizeof(pkt), "#cmd1,bala2-v1,a3f91c20,0,get,-", DUMMY_HMAC_KEY);
  const PidCmdParseResult rZero =
      pidParseVerifiedCommand(pkt, len, kTestDeviceId, kTestBootId, DUMMY_HMAC_KEY, cmd);
  TEST_ASSERT_NOT_EQUAL_INT(static_cast<int>(PidCmdParseResult::Ok), static_cast<int>(rZero));
  TEST_ASSERT_EQUAL_UINT32(0, cmd.cmdSeq);

  // 알 수 없는 op는 UnknownOp이지만 cmdSeq가 채워져 에러 ACK 회신 가능해야 함
  len = signCmdForTest(pkt, sizeof(pkt), "#cmd1,bala2-v1,a3f91c20,7,reboot,-", DUMMY_HMAC_KEY);
  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(PidCmdParseResult::UnknownOp),
      static_cast<int>(pidParseVerifiedCommand(pkt, len, kTestDeviceId, kTestBootId, DUMMY_HMAC_KEY,
                                               cmd)));
  TEST_ASSERT_EQUAL_UINT32(7, cmd.cmdSeq);
}

void test_parse_cmd_rejects_duplicate_key_nan_inf_trailing_garbage_empty_set() {
  const char* invalidPayloads[] = {
      "kp=1;kp=2",        // 중복 키
      "kp=nan",           // NaN
      "kp=NaN",           // NaN 대소문자
      "ki=inf",           // Inf
      "kd=-inf",          // -Inf
      "kp=1.2abc",        // 비숫자 꼬리 문자
      "kp=0x10",          // 16진수 표기
      "kp= 1.0",          // 공백 포함
      "-",                // set에서 '-' 빈 페이로드
      "unknown=1.0",      // 알 수 없는 키
      "kp=1.0;",          // 빈 끝 토큰
      ";kp=1.0",          // 빈 앞 토큰
      "kp=",              // 빈 값
      "=1.0",             // 빈 키
      "kp=.",             // 숫자 없는 점
  };

  for (size_t i = 0; i < sizeof(invalidPayloads) / sizeof(invalidPayloads[0]); ++i) {
    char canonical[256];
    char pkt[384];
    snprintf(canonical, sizeof(canonical), "#cmd1,bala2-v1,a3f91c20,%u,set,%s",
             static_cast<unsigned>(i + 1), invalidPayloads[i]);
    const size_t len = signCmdForTest(pkt, sizeof(pkt), canonical, DUMMY_HMAC_KEY);
    PidCommand cmd = {};
    const PidCmdParseResult res =
        pidParseVerifiedCommand(pkt, len, kTestDeviceId, kTestBootId, DUMMY_HMAC_KEY, cmd);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(PidCmdParseResult::InvalidParam), static_cast<int>(res));
    TEST_ASSERT_EQUAL_UINT32(static_cast<uint32_t>(i + 1), cmd.cmdSeq);
  }

  // 범위 초과는 OutOfRange이며 cmdSeq 보존
  char pkt[384];
  const size_t len = signCmdForTest(pkt, sizeof(pkt),
                                    "#cmd1,bala2-v1,a3f91c20,42,set,kp=10;kd=999", DUMMY_HMAC_KEY);
  PidCommand cmd = {};
  const PidCmdParseResult res =
      pidParseVerifiedCommand(pkt, len, kTestDeviceId, kTestBootId, DUMMY_HMAC_KEY, cmd);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidCmdParseResult::OutOfRange), static_cast<int>(res));
  TEST_ASSERT_EQUAL_UINT32(42, cmd.cmdSeq);
}

void test_tracker_monotonic_and_idempotent_retry() {
  PidCmdTracker tracker;
  pidCmdTrackerInit(tracker);

  // seq=0은 항상 Drop
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidCmdDisposition::Drop),
                        static_cast<int>(pidCmdTrackerCheck(tracker, 0, PidOp::Get, "-")));

  // seq=1 최초 실행
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidCmdDisposition::Execute),
                        static_cast<int>(pidCmdTrackerCheck(tracker, 1, PidOp::Set, "kp=10.0")));
  pidCmdTrackerRecord(tracker, 1, PidOp::Set, "kp=10.0", true, PidError::None);

  // seq=1 동일 op·동일 페이로드 -> ReplayAck (부작용 없이 재응답)
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidCmdDisposition::ReplayAck),
                        static_cast<int>(pidCmdTrackerCheck(tracker, 1, PidOp::Set, "kp=10.0")));

  // seq=1 다른 페이로드 또는 다른 op -> Drop
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidCmdDisposition::Drop),
                        static_cast<int>(pidCmdTrackerCheck(tracker, 1, PidOp::Set, "kp=20.0")));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidCmdDisposition::Drop),
                        static_cast<int>(pidCmdTrackerCheck(tracker, 1, PidOp::Save, "kp=10.0")));

  // seq=2 실행 후 seq=1은 과거 순번이므로 Drop
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidCmdDisposition::Execute),
                        static_cast<int>(pidCmdTrackerCheck(tracker, 2, PidOp::Save, "-")));
  pidCmdTrackerRecord(tracker, 2, PidOp::Save, "-", false, PidError::MotorsRunning);

  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidCmdDisposition::Drop),
                        static_cast<int>(pidCmdTrackerCheck(tracker, 1, PidOp::Set, "kp=10.0")));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidCmdDisposition::ReplayAck),
                        static_cast<int>(pidCmdTrackerCheck(tracker, 2, PidOp::Save, "-")));
  TEST_ASSERT_FALSE(tracker.lastOk);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidError::MotorsRunning),
                        static_cast<int>(tracker.lastErr));
}

void test_format_ack_matches_golden_vector_and_buffer_guard() {
  // 표본 3 (#ack1 ok)
  const PidParams params = {12.5f, 0.1f, 0.45f, -0.3f, 1, false};
  const char* expected =
      "#ack1,bala2-v1,a3f91c20,1,ok,-,15200,1,0,12.5000,0.1000,0.4500,-0.3000,"
      "hmac256:a6f3e36c654f6d36cc234582a08c8f2a4aa1dd5a11f4a54afe7620dc169cc154\n";
  const size_t exactLen = strlen(expected);

  char out[kPidMaxPacketBytes];
  const size_t len = pidFormatAck(out, sizeof(out), kTestDeviceId, kTestBootId, 1, true,
                                  PidError::None, 15200, params, DUMMY_HMAC_KEY);
  TEST_ASSERT_EQUAL_UINT32(exactLen, len);
  TEST_ASSERT_EQUAL_STRING(expected, out);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, out, len + 1);

  // 키가 비어 있으면 fail-closed: 0 반환 + out[0]='\0'
  out[0] = 'X';
  TEST_ASSERT_EQUAL_UINT32(0, pidFormatAck(out, sizeof(out), kTestDeviceId, kTestBootId, 1, true,
                                           PidError::None, 15200, params, ""));
  TEST_ASSERT_EQUAL_CHAR('\0', out[0]);

  // 버퍼가 NUL 포함 1바이트 부족하면 0 반환 + out[0]='\0' + 경계 밖 불변
  char guarded[256];
  memset(guarded, 0x5A, sizeof(guarded));
  const size_t resSmall = pidFormatAck(guarded, exactLen, kTestDeviceId, kTestBootId, 1, true,
                                       PidError::None, 15200, params, DUMMY_HMAC_KEY);
  TEST_ASSERT_EQUAL_UINT32(0, resSmall);
  TEST_ASSERT_EQUAL_CHAR('\0', guarded[0]);
  TEST_ASSERT_EQUAL_UINT8(0x5A, static_cast<uint8_t>(guarded[exactLen]));

  // 정확히 exactLen + 1이면 성공
  memset(guarded, 0x5A, sizeof(guarded));
  const size_t resExact = pidFormatAck(guarded, exactLen + 1, kTestDeviceId, kTestBootId, 1, true,
                                       PidError::None, 15200, params, DUMMY_HMAC_KEY);
  TEST_ASSERT_EQUAL_UINT32(exactLen, resExact);
  TEST_ASSERT_EQUAL_STRING(expected, guarded);
  TEST_ASSERT_EQUAL_UINT8(0x5A, static_cast<uint8_t>(guarded[exactLen + 1]));
}

void test_parse_serial_line_get_set_save_reset_and_errors() {
  PidOp op = PidOp::Get;
  PidPatch patch = {};

  // 비-pid 줄은 NotPid
  TEST_ASSERT_EQUAL_INT(static_cast<int>(SerialPidParseResult::NotPid),
                        static_cast<int>(pidParseSerialLine("", op, patch)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(SerialPidParseResult::NotPid),
                        static_cast<int>(pidParseSerialLine("   ", op, patch)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(SerialPidParseResult::NotPid),
                        static_cast<int>(pidParseSerialLine("status", op, patch)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(SerialPidParseResult::NotPid),
                        static_cast<int>(pidParseSerialLine("pidx get", op, patch)));

  // pid get / save / reset
  TEST_ASSERT_EQUAL_INT(static_cast<int>(SerialPidParseResult::Ok),
                        static_cast<int>(pidParseSerialLine("pid get", op, patch)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidOp::Get), static_cast<int>(op));

  TEST_ASSERT_EQUAL_INT(static_cast<int>(SerialPidParseResult::Ok),
                        static_cast<int>(pidParseSerialLine("  pid   save \r\n", op, patch)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidOp::Save), static_cast<int>(op));

  TEST_ASSERT_EQUAL_INT(static_cast<int>(SerialPidParseResult::Ok),
                        static_cast<int>(pidParseSerialLine("pid reset", op, patch)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidOp::Reset), static_cast<int>(op));

  // pid set 복수 키
  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(SerialPidParseResult::Ok),
      static_cast<int>(pidParseSerialLine("pid set kp=12.5 target_deg=-0.3", op, patch)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidOp::Set), static_cast<int>(op));
  TEST_ASSERT_TRUE(patch.hasKp);
  TEST_ASSERT_FALSE(patch.hasKi);
  TEST_ASSERT_FALSE(patch.hasKd);
  TEST_ASSERT_TRUE(patch.hasTargetDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 12.5f, patch.kp);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.3f, patch.targetDeg);

  // 오류 케이스: 구문 오류, 중복 키, NaN, 범위 초과
  TEST_ASSERT_EQUAL_INT(static_cast<int>(SerialPidParseResult::InvalidSyntax),
                        static_cast<int>(pidParseSerialLine("pid", op, patch)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(SerialPidParseResult::InvalidSyntax),
                        static_cast<int>(pidParseSerialLine("pid get extra", op, patch)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(SerialPidParseResult::InvalidSyntax),
                        static_cast<int>(pidParseSerialLine("pid set", op, patch)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(SerialPidParseResult::InvalidSyntax),
                        static_cast<int>(pidParseSerialLine("pid foo", op, patch)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(SerialPidParseResult::InvalidParam),
                        static_cast<int>(pidParseSerialLine("pid set kp=1 kp=2", op, patch)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(SerialPidParseResult::InvalidParam),
                        static_cast<int>(pidParseSerialLine("pid set kp=nan", op, patch)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(SerialPidParseResult::OutOfRange),
                        static_cast<int>(pidParseSerialLine("pid set kp=250", op, patch)));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_default_and_bounds_validation);
  RUN_TEST(test_partial_patch_is_atomic_on_error);
  RUN_TEST(test_parse_cmd_golden_vectors_set_and_save);
  RUN_TEST(test_parse_cmd_fail_closed_when_key_empty_or_wrong_hmac);
  RUN_TEST(test_parse_cmd_rejects_wrong_device_or_boot_id_or_zero_seq);
  RUN_TEST(test_parse_cmd_rejects_duplicate_key_nan_inf_trailing_garbage_empty_set);
  RUN_TEST(test_tracker_monotonic_and_idempotent_retry);
  RUN_TEST(test_format_ack_matches_golden_vector_and_buffer_guard);
  RUN_TEST(test_parse_serial_line_get_set_save_reset_and_errors);
  return UNITY_END();
}
