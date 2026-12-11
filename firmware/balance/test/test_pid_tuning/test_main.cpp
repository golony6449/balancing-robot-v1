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
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, def.vkp);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, def.vki);
  TEST_ASSERT_EQUAL_UINT32(0, def.revision);
  TEST_ASSERT_FALSE(def.persisted);
  TEST_ASSERT_TRUE(pidParamsValuesValid(def));

  // 상하한 경계값 통과
  PidParams upper = {kPidKpMax, kPidKiMax, kPidKdMax, kPidTargetDegMax,
                     0,         false,     kPidVkpMax, kPidVkiMax};
  TEST_ASSERT_TRUE(pidParamsValuesValid(upper));
  PidParams lower = {kPidKpMin, kPidKiMin, kPidKdMin, kPidTargetDegMin,
                     0,         false,     kPidVkpMin, kPidVkiMin};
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

  // 속도 루프 계수 vkp/vki 경계·음수·상한 초과 거부
  bad = def;
  bad.vkp = -0.01f;
  TEST_ASSERT_FALSE(pidParamsValuesValid(bad));
  bad = def;
  bad.vkp = 50.01f;
  TEST_ASSERT_FALSE(pidParamsValuesValid(bad));
  bad = def;
  bad.vki = -0.01f;
  TEST_ASSERT_FALSE(pidParamsValuesValid(bad));
  bad = def;
  bad.vki = 50.01f;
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
  bad = def;
  bad.vkp = INFINITY;
  TEST_ASSERT_FALSE(pidParamsValuesValid(bad));
  bad = def;
  bad.vki = NAN;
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
  PidParams cur = {5.0f, 0.2f, 0.3f, -0.5f, 3, true, 1.5f, 2.5f};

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
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.5f, cur.vkp);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 2.5f, cur.vki);
  TEST_ASSERT_EQUAL_UINT32(3, cur.revision);
  TEST_ASSERT_TRUE(cur.persisted);

  // vkp는 유효하지만 vki가 범위 초과: vkp까지 바뀌지 않는다(원자적 검증).
  PidPatch badSpeed = {};
  badSpeed.hasVkp = true;
  badSpeed.vkp = 2.0f;
  badSpeed.hasVki = true;
  badSpeed.vki = 50.1f;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidError::OutOfRange),
                        static_cast<int>(pidParamsApplyPatch(cur, badSpeed)));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.5f, cur.vkp);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 2.5f, cur.vki);
  TEST_ASSERT_EQUAL_UINT32(3, cur.revision);
  TEST_ASSERT_TRUE(cur.persisted);

  // 빈 패치는 InvalidParam
  PidPatch emptyPatch = {};
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidError::InvalidParam),
                        static_cast<int>(pidParamsApplyPatch(cur, emptyPatch)));
  TEST_ASSERT_EQUAL_UINT32(3, cur.revision);
  TEST_ASSERT_TRUE(cur.persisted);

  // NaN 포함 패치는 InvalidParam (속도 계수 포함)
  PidPatch nanPatch = {};
  nanPatch.hasKp = true;
  nanPatch.kp = 10.0f;
  nanPatch.hasVki = true;
  nanPatch.vki = NAN;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidError::InvalidParam),
                        static_cast<int>(pidParamsApplyPatch(cur, nanPatch)));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 5.0f, cur.kp);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 2.5f, cur.vki);
  TEST_ASSERT_EQUAL_UINT32(3, cur.revision);

  // 정상 부분 갱신: kp·targetDeg만 바뀌고 ki·kd·vkp·vki 유지, revision 증가, persisted=false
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
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.5f, cur.vkp);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 2.5f, cur.vki);
  TEST_ASSERT_EQUAL_UINT32(4, cur.revision);
  TEST_ASSERT_FALSE(cur.persisted);

  // 속도 계수만 바꾸는 부분 갱신도 나머지를 유지한다.
  PidPatch speedPatch = {};
  speedPatch.hasVkp = true;
  speedPatch.vkp = 3.0f;
  speedPatch.hasVki = true;
  speedPatch.vki = 4.0f;
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidError::None),
                        static_cast<int>(pidParamsApplyPatch(cur, speedPatch)));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 12.5f, cur.kp);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.25f, cur.targetDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 3.0f, cur.vkp);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 4.0f, cur.vki);
  TEST_ASSERT_EQUAL_UINT32(5, cur.revision);
  TEST_ASSERT_FALSE(cur.persisted);

  // reset은 6개 모두 0으로 되돌리고 revision 증가, persisted=false
  cur.persisted = true;
  pidParamsReset(cur);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, cur.kp);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, cur.ki);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, cur.kd);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, cur.targetDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, cur.vkp);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, cur.vki);
  TEST_ASSERT_EQUAL_UINT32(6, cur.revision);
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

  // 표본 3 (SCRUM-367, #cmd1 set vkp/vki, 끝 \n 포함): 속도 루프 계수만 바꾼다.
  const char* sample3 =
      "#cmd1,bala2-v1,a3f91c20,7,set,vkp=2.5;vki=0.5,"
      "hmac256:ce9076703564bb25cd7a48741138f5edee9a4f60061f90afb2919312b08e1b58\n";
  PidCommand cmd3 = {};
  const PidCmdParseResult r3 = pidParseVerifiedCommand(sample3, strlen(sample3), kTestDeviceId,
                                                       kTestBootId, DUMMY_HMAC_KEY, cmd3);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidCmdParseResult::Ok), static_cast<int>(r3));
  TEST_ASSERT_EQUAL_UINT32(7, cmd3.cmdSeq);
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidOp::Set), static_cast<int>(cmd3.op));
  TEST_ASSERT_TRUE(cmd3.patch.hasVkp);
  TEST_ASSERT_TRUE(cmd3.patch.hasVki);
  TEST_ASSERT_FALSE(cmd3.patch.hasKp);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.5f, cmd3.patch.vkp);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f, cmd3.patch.vki);
  TEST_ASSERT_EQUAL_STRING("vkp=2.5;vki=0.5", cmd3.rawPayload);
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
      "vkp=nan",          // 속도 비례 NaN
      "vki=inf",          // 속도 적분 Inf
      "vkp=1;vkp=2",      // 속도 비례 중복 키
      "vki=1;vki=2",      // 속도 적분 중복 키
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

  // 범위 초과(기존·속도 계수 모두)는 OutOfRange이며 cmdSeq 보존
  const char* outOfRangePayloads[] = {
      "kp=10;kd=999",
      "vkp=-0.1",
      "vki=50.1",
  };
  for (size_t i = 0; i < sizeof(outOfRangePayloads) / sizeof(outOfRangePayloads[0]); ++i) {
    char canonical[256];
    char pkt[384];
    snprintf(canonical, sizeof(canonical), "#cmd1,bala2-v1,a3f91c20,%u,set,%s",
             static_cast<unsigned>(42 + i), outOfRangePayloads[i]);
    const size_t len = signCmdForTest(pkt, sizeof(pkt), canonical, DUMMY_HMAC_KEY);
    PidCommand cmd = {};
    const PidCmdParseResult res =
        pidParseVerifiedCommand(pkt, len, kTestDeviceId, kTestBootId, DUMMY_HMAC_KEY, cmd);
    TEST_ASSERT_EQUAL_INT(static_cast<int>(PidCmdParseResult::OutOfRange), static_cast<int>(res));
    TEST_ASSERT_EQUAL_UINT32(static_cast<uint32_t>(42 + i), cmd.cmdSeq);
  }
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
  // 표본 2 (SCRUM-367, #ack1 16필드): auth 앞 정준 문자열 15필드에 vkp·vki가 포함되고,
  // HMAC은 그 15필드 전체를 서명한다.
  PidParams params = pidParamsDefault();
  params.kp = 50.0f;
  params.ki = 1.0f;
  params.kd = 2.0f;
  params.targetDeg = 2.0f;
  params.vkp = 2.5f;
  params.vki = 0.5f;
  params.revision = 4;
  params.persisted = false;

  const char* expected =
      "#ack1,bala2-v1,a3f91c20,7,ok,-,12345,4,0,50.0000,1.0000,2.0000,2.0000,2.5000,0.5000,"
      "hmac256:a8413e27efa2a4a28bc8ffebdba09e7ac0bc50531581da2f740d68444c8fd5f0\n";
  const size_t exactLen = strlen(expected);

  // auth 앞 정준 문자열은 15필드(쉼표 14개)이고, auth를 더하면 총 16필드다.
  const char* authMarker = strstr(expected, ",hmac256:");
  TEST_ASSERT_NOT_NULL(authMarker);
  size_t canonCommas = 0;
  for (const char* p = expected; p < authMarker; ++p) {
    if (*p == ',') ++canonCommas;
  }
  TEST_ASSERT_EQUAL_UINT32(14, canonCommas);

  char out[kPidMaxPacketBytes];
  const size_t len = pidFormatAck(out, sizeof(out), kTestDeviceId, kTestBootId, 7, true,
                                  PidError::None, 12345, params, DUMMY_HMAC_KEY);
  TEST_ASSERT_EQUAL_UINT32(exactLen, len);
  TEST_ASSERT_EQUAL_STRING(expected, out);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, out, len + 1);

  // 키가 비어 있으면 fail-closed: 0 반환 + out[0]='\0'
  out[0] = 'X';
  TEST_ASSERT_EQUAL_UINT32(0, pidFormatAck(out, sizeof(out), kTestDeviceId, kTestBootId, 7, true,
                                           PidError::None, 12345, params, ""));
  TEST_ASSERT_EQUAL_CHAR('\0', out[0]);

  // 버퍼가 NUL 포함 1바이트 부족하면 0 반환 + out[0]='\0' + 경계 밖 불변
  char guarded[256];
  memset(guarded, 0x5A, sizeof(guarded));
  const size_t resSmall = pidFormatAck(guarded, exactLen, kTestDeviceId, kTestBootId, 7, true,
                                       PidError::None, 12345, params, DUMMY_HMAC_KEY);
  TEST_ASSERT_EQUAL_UINT32(0, resSmall);
  TEST_ASSERT_EQUAL_CHAR('\0', guarded[0]);
  TEST_ASSERT_EQUAL_UINT8(0x5A, static_cast<uint8_t>(guarded[exactLen]));

  // 정확히 exactLen + 1이면 성공
  memset(guarded, 0x5A, sizeof(guarded));
  const size_t resExact = pidFormatAck(guarded, exactLen + 1, kTestDeviceId, kTestBootId, 7, true,
                                       PidError::None, 12345, params, DUMMY_HMAC_KEY);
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

  // 속도 루프 계수만 바꾸는 시리얼 명령(SCRUM-367).
  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(SerialPidParseResult::Ok),
      static_cast<int>(pidParseSerialLine("pid set vkp=2.5 vki=0.5", op, patch)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(PidOp::Set), static_cast<int>(op));
  TEST_ASSERT_TRUE(patch.hasVkp);
  TEST_ASSERT_TRUE(patch.hasVki);
  TEST_ASSERT_FALSE(patch.hasKp);
  TEST_ASSERT_FALSE(patch.hasKi);
  TEST_ASSERT_FALSE(patch.hasKd);
  TEST_ASSERT_FALSE(patch.hasTargetDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.5f, patch.vkp);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.5f, patch.vki);

  // 여섯 키를 한 줄로 모두 지정할 수 있다.
  TEST_ASSERT_EQUAL_INT(
      static_cast<int>(SerialPidParseResult::Ok),
      static_cast<int>(pidParseSerialLine(
          "pid set kp=50 ki=1 kd=2 target_deg=2 vkp=2.5 vki=0.5", op, patch)));
  TEST_ASSERT_TRUE(patch.hasKp);
  TEST_ASSERT_TRUE(patch.hasKi);
  TEST_ASSERT_TRUE(patch.hasKd);
  TEST_ASSERT_TRUE(patch.hasTargetDeg);
  TEST_ASSERT_TRUE(patch.hasVkp);
  TEST_ASSERT_TRUE(patch.hasVki);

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
  TEST_ASSERT_EQUAL_INT(static_cast<int>(SerialPidParseResult::InvalidParam),
                        static_cast<int>(pidParseSerialLine("pid set vki=1 vki=2", op, patch)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(SerialPidParseResult::InvalidParam),
                        static_cast<int>(pidParseSerialLine("pid set vkp=nan", op, patch)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(SerialPidParseResult::OutOfRange),
                        static_cast<int>(pidParseSerialLine("pid set vkp=-0.1", op, patch)));
  TEST_ASSERT_EQUAL_INT(static_cast<int>(SerialPidParseResult::OutOfRange),
                        static_cast<int>(pidParseSerialLine("pid set vki=50.1", op, patch)));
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
