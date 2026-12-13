// 텔레메트리 UDP 패킷 HMAC-SHA256 서명(SCRUM-394)·14열 샘플(SCRUM-438) PC 단위 테스트. 실행: pio test -e native
#include <unity.h>

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>

#include "hmac_sha256.h"
#include "telemetry_packet.h"

void setUp() {}

void tearDown() {}

void test_rfc4231_case2_short_key() {
  const char* key = "Jefe";
  const char* msg = "what do ya want for nothing?";
  uint8_t digest[kSha256DigestBytes];
  char hex[kSha256HexChars + 1];

  hmacSha256(reinterpret_cast<const uint8_t*>(key), strlen(key),
             reinterpret_cast<const uint8_t*>(msg), strlen(msg), digest);
  bytesToLowerHex(digest, sizeof(digest), hex);

  TEST_ASSERT_EQUAL_STRING(
      "5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843", hex);
}

void test_rfc4231_case6_key_longer_than_block() {
  uint8_t key[131];
  memset(key, 0xaa, sizeof(key));
  const char* msg = "Test Using Larger Than Block-Size Key - Hash Key First";
  uint8_t digest[kSha256DigestBytes];
  char hex[kSha256HexChars + 1];

  hmacSha256(key, sizeof(key), reinterpret_cast<const uint8_t*>(msg), strlen(msg), digest);
  bytesToLowerHex(digest, sizeof(digest), hex);

  TEST_ASSERT_EQUAL_STRING(
      "60e431591ee0b67f0d8a26aacbf5b77f8e0bc6213728c5140546040f0ee37f54", hex);
}

void test_streaming_matches_oneshot_across_chunk_boundaries() {
  // SHA-256 패딩 경계(0, 3, 55, 56, 63, 64, 150바이트)에서 스트리밍과 원샷 결과를 교차 확인한다.
  const uint8_t key[] = "streaming-boundary-test-key";
  const size_t keyLen = sizeof(key) - 1;

  uint8_t message[160];
  for (size_t i = 0; i < sizeof(message); ++i) {
    message[i] = static_cast<uint8_t>((i * 37 + 11) & 0xff);
  }

  const size_t lengths[] = {0, 3, 55, 56, 63, 64, 65, 128, 150};
  for (size_t idx = 0; idx < sizeof(lengths) / sizeof(lengths[0]); ++idx) {
    const size_t len = lengths[idx];
    uint8_t oneshot[kSha256DigestBytes];
    uint8_t streamed[kSha256DigestBytes];

    hmacSha256(key, keyLen, message, len, oneshot);

    HmacSha256Ctx ctx;
    hmacSha256Init(ctx, key, keyLen);
    hmacSha256Update(ctx, nullptr, 0);  // 빈 청크 입력 안전 확인
    for (size_t i = 0; i < len; ++i) {
      hmacSha256Update(ctx, &message[i], 1);
    }
    hmacSha256Update(ctx, message, 0);
    hmacSha256Final(ctx, streamed);

    TEST_ASSERT_EQUAL_UINT8_ARRAY(oneshot, streamed, kSha256DigestBytes);
  }
}

void test_constant_time_equal() {
  uint8_t a[kSha256DigestBytes];
  uint8_t b[kSha256DigestBytes];
  for (size_t i = 0; i < kSha256DigestBytes; ++i) {
    a[i] = static_cast<uint8_t>(i * 7 + 3);
    b[i] = a[i];
  }

  TEST_ASSERT_TRUE(constantTimeEqual(a, b, kSha256DigestBytes));
  TEST_ASSERT_TRUE(constantTimeEqual(a, b, 0));

  b[0] ^= 0x80;
  TEST_ASSERT_FALSE(constantTimeEqual(a, b, kSha256DigestBytes));
  b[0] = a[0];

  b[15] ^= 0x01;
  TEST_ASSERT_FALSE(constantTimeEqual(a, b, kSha256DigestBytes));
  b[15] = a[15];

  b[kSha256DigestBytes - 1] ^= 0x01;
  TEST_ASSERT_FALSE(constantTimeEqual(a, b, kSha256DigestBytes));
}

void test_format_batch_without_key_keeps_dash_auth() {
  const TelemetrySample samples[2] = {
      {12050, 'N', -1.23f, -1.10f, -1.18f, 0.45f, 100, 5002, 0, 0, 0, 0, 0.25f, -45.0f},
      {12070, 'N', -1.21f, -1.08f, -1.17f, 0.32f, 100, 5002, 0, 0, 0, 0, 0.0f, 0.0f},
  };
  const char* expected =
      "#v1,bala2-v1,a3f91c20,42,-\n"
      "12050,N,-1.23,-1.10,-1.18,0.45,100,5002,0,0,0,0,0.25,-45.00\n"
      "12070,N,-1.21,-1.08,-1.17,0.32,100,5002,0,0,0,0,0.00,0.00\n";

  char outDefault[kTelemetryMaxPacketBytes];
  const size_t lenDefault =
      telemetryFormatBatch(outDefault, sizeof(outDefault), "bala2-v1", "a3f91c20", 42, samples, 2);
  TEST_ASSERT_EQUAL_UINT32(strlen(expected), lenDefault);
  TEST_ASSERT_EQUAL_STRING(expected, outDefault);

  char outNull[kTelemetryMaxPacketBytes];
  const size_t lenNull = telemetryFormatBatch(outNull, sizeof(outNull), "bala2-v1", "a3f91c20", 42,
                                              samples, 2, nullptr);
  TEST_ASSERT_EQUAL_UINT32(strlen(expected), lenNull);
  TEST_ASSERT_EQUAL_STRING(expected, outNull);

  char outEmpty[kTelemetryMaxPacketBytes];
  const size_t lenEmpty =
      telemetryFormatBatch(outEmpty, sizeof(outEmpty), "bala2-v1", "a3f91c20", 42, samples, 2, "");
  TEST_ASSERT_EQUAL_UINT32(strlen(expected), lenEmpty);
  TEST_ASSERT_EQUAL_STRING(expected, outEmpty);
}

void test_format_batch_matches_golden_vector_two_samples() {
  const TelemetrySample samples[2] = {
      {12050, 'N', -1.23f, -1.10f, -1.18f, 0.45f, 100, 5002, 0, 0, 0, 0, 0.25f, -45.0f},
      {12070, 'N', -1.21f, -1.08f, -1.17f, 0.32f, 100, 5002, 0, 0, 0, 0, 0.0f, 0.0f},
  };
  const char* expected =
      "#v1,bala2-v1,a3f91c20,42,"
      "hmac256:0fb59811bce7bfee31a724d509b5288d0501195582400efa62cda6a1a03774a5\n"
      "12050,N,-1.23,-1.10,-1.18,0.45,100,5002,0,0,0,0,0.25,-45.00\n"
      "12070,N,-1.21,-1.08,-1.17,0.32,100,5002,0,0,0,0,0.00,0.00\n";

  char out[kTelemetryMaxPacketBytes];
  const size_t len = telemetryFormatBatch(out, sizeof(out), "bala2-v1", "a3f91c20", 42, samples, 2,
                                          "test-shared-secret-394");

  TEST_ASSERT_EQUAL_UINT32(strlen(expected), len);
  TEST_ASSERT_EQUAL_STRING(expected, out);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, out, len + 1);
}

void test_format_batch_matches_golden_vector_nan_sample() {
  const TelemetrySample samples[1] = {
      {1000, 'W', NAN, 0.00f, NAN, 0.12f, 75, 0, 0, 0, 0, 0, 0.0f, 0.0f},
  };
  const char* expected =
      "#v1,bala2-v1,a3f91c20,0,"
      "hmac256:07aaf1379e5e8e9e5b348ef498eb5c5d0579cc046a53a2d0fed15ce70c433942\n"
      "1000,W,nan,0.00,nan,0.12,75,0,0,0,0,0,0.00,0.00\n";

  char out[kTelemetryMaxPacketBytes];
  const size_t len = telemetryFormatBatch(out, sizeof(out), "bala2-v1", "a3f91c20", 0, samples, 1,
                                          "test-shared-secret-394");

  TEST_ASSERT_EQUAL_UINT32(strlen(expected), len);
  TEST_ASSERT_EQUAL_STRING(expected, out);
  TEST_ASSERT_EQUAL_UINT8_ARRAY(expected, out, len + 1);
}

void test_format_batch_fails_safely_when_buffer_too_small_for_hmac() {
  const TelemetrySample samples[1] = {
      {1000, 'W', NAN, 0.00f, NAN, 0.12f, 75, 0, 0, 0, 0, 0, 0.0f, 0.0f},
  };
  const char* expectedSigned =
      "#v1,bala2-v1,a3f91c20,0,"
      "hmac256:07aaf1379e5e8e9e5b348ef498eb5c5d0579cc046a53a2d0fed15ce70c433942\n"
      "1000,W,nan,0.00,nan,0.12,75,0,0,0,0,0,0.00,0.00\n";
  const size_t exactLen = strlen(expectedSigned);

  // 미서명일 때는 충분하지만 서명(72바이트)이 들어가면 부족한 버퍼 크기(NUL 1바이트 부족 포함)
  char guarded[256];
  memset(guarded, 0x5A, sizeof(guarded));
  const size_t resTooSmall = telemetryFormatBatch(guarded, exactLen, "bala2-v1", "a3f91c20", 0,
                                                  samples, 1, "test-shared-secret-394");
  TEST_ASSERT_EQUAL_UINT32(0, resTooSmall);
  TEST_ASSERT_EQUAL_CHAR('\0', guarded[0]);
  TEST_ASSERT_EQUAL_UINT8(0x5A, static_cast<uint8_t>(guarded[exactLen]));

  // 정확히 NUL까지 들어가는 크기(exactLen + 1)에서는 성공해야 한다.
  memset(guarded, 0x5A, sizeof(guarded));
  const size_t resExact = telemetryFormatBatch(guarded, exactLen + 1, "bala2-v1", "a3f91c20", 0,
                                               samples, 1, "test-shared-secret-394");
  TEST_ASSERT_EQUAL_UINT32(exactLen, resExact);
  TEST_ASSERT_EQUAL_STRING(expectedSigned, guarded);
  TEST_ASSERT_EQUAL_UINT8(0x5A, static_cast<uint8_t>(guarded[exactLen + 1]));

  // outSize가 넉넉해도 kTelemetryMaxPacketBytes(1024B) 상한을 넘으면 0을 반환해야 한다.
  char hugeDeviceId[1000];
  memset(hugeDeviceId, 'x', sizeof(hugeDeviceId) - 1);
  hugeDeviceId[sizeof(hugeDeviceId) - 1] = '\0';
  char largeOut[2048];
  largeOut[0] = 'A';
  const size_t resOverMax = telemetryFormatBatch(largeOut, sizeof(largeOut), hugeDeviceId,
                                                 "a3f91c20", 0, samples, 1, "test-shared-secret-394");
  TEST_ASSERT_EQUAL_UINT32(0, resOverMax);
  TEST_ASSERT_EQUAL_CHAR('\0', largeOut[0]);
}

void test_format_batch_14_columns_and_drive_nan() {
  // 14열 순서: t_ms,mode,tilt,gyro,filt,gx,bat,jitter_max_us,enc_l,enc_r,motor_l,motor_r,drv_v,drv_w
  const TelemetrySample samples[1] = {
      {500, 'N', 1.0f, 2.0f, 3.0f, 4.0f, 50, 5100, -12, 34, -56, 78, -0.3f, NAN},
  };
  const char* expected =
      "#v1,bala2-v1,a3f91c20,1,-\n"
      "500,N,1.00,2.00,3.00,4.00,50,5100,-12,34,-56,78,-0.30,nan\n";
  char out[kTelemetryMaxPacketBytes];
  const size_t len =
      telemetryFormatBatch(out, sizeof(out), "bala2-v1", "a3f91c20", 1, samples, 1);
  TEST_ASSERT_EQUAL_UINT32(strlen(expected), len);
  TEST_ASSERT_EQUAL_STRING(expected, out);

  // 샘플 줄의 쉼표는 13개(= 14열)다.
  const char* line = strchr(out, '\n') + 1;
  size_t commas = 0;
  for (const char* p = line; *p != '\n'; ++p) {
    if (*p == ',') ++commas;
  }
  TEST_ASSERT_EQUAL_UINT32(13, commas);
}

void test_format_batch_worst_case_five_samples_fit_1024() {
  // 모든 열이 가장 길게 찍히는 값: 실수 열은 15자(16바이트 버퍼 한도), 정수 열은 최소값,
  // 순번·시각은 uint32 최대값. 이 경우에도 서명 포함 5샘플 패킷이 1024바이트 안에 들어야 한다.
  const float longFloat = -99999999999.0f;  // "%.2f" → 15자
  char probe[32];
  snprintf(probe, sizeof(probe), "%.2f", static_cast<double>(longFloat));
  TEST_ASSERT_EQUAL_UINT32(15, strlen(probe));

  TelemetrySample samples[kTelemetryMaxBatchSamples];
  for (size_t i = 0; i < kTelemetryMaxBatchSamples; ++i) {
    samples[i] = {0xFFFFFFFFu, 'N',       longFloat,   longFloat, longFloat,
                  longFloat,   INT32_MIN, 0xFFFFFFFFu, INT32_MIN, INT32_MIN,
                  INT32_MIN,   INT32_MIN, longFloat,   longFloat};
  }

  char out[kTelemetryMaxPacketBytes + 64];
  const size_t len = telemetryFormatBatch(out, sizeof(out), "bala2-v1", "a3f91c20", 0xFFFFFFFFu,
                                          samples, kTelemetryMaxBatchSamples,
                                          "test-shared-secret-394");
  TEST_ASSERT_TRUE(len > 0);
  TEST_ASSERT_TRUE(len <= kTelemetryMaxPacketBytes);
  TEST_ASSERT_EQUAL_UINT32(strlen(out), len);

  // 줄 수: 헤더 1 + 샘플 5
  size_t lines = 0;
  for (size_t i = 0; i < len; ++i) {
    if (out[i] == '\n') ++lines;
  }
  TEST_ASSERT_EQUAL_UINT32(1 + kTelemetryMaxBatchSamples, lines);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_rfc4231_case2_short_key);
  RUN_TEST(test_rfc4231_case6_key_longer_than_block);
  RUN_TEST(test_streaming_matches_oneshot_across_chunk_boundaries);
  RUN_TEST(test_constant_time_equal);
  RUN_TEST(test_format_batch_without_key_keeps_dash_auth);
  RUN_TEST(test_format_batch_matches_golden_vector_two_samples);
  RUN_TEST(test_format_batch_matches_golden_vector_nan_sample);
  RUN_TEST(test_format_batch_fails_safely_when_buffer_too_small_for_hmac);
  RUN_TEST(test_format_batch_14_columns_and_drive_nan);
  RUN_TEST(test_format_batch_worst_case_five_samples_fit_1024);
  return UNITY_END();
}
