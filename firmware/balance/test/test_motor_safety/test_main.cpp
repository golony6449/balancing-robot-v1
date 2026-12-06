// 모터 안전 게이트(SCRUM-362) PC 단위 테스트. 실행: pio test -e native
#include <unity.h>

#include <cmath>

#include "bala_motor.h"
#include "motor_safety.h"

namespace {

SafetyState st;
uint32_t estopCount = 0;
uint32_t clearCount = 0;

SafetyOutput step(float deg, bool requested, Mode mode = Mode::Normal, bool imuOk = true) {
  SafetyInput in = {mode, imuOk, deg, requested, estopCount, clearCount};
  return safetyStep(st, in);
}

// 손을 뗀 채 수평으로 한 걸음 걸어 무장시킨다.
void arm() { step(0.0f, false); }

void assertAllowed(const SafetyOutput& o) {
  TEST_ASSERT_TRUE(o.allow);
  TEST_ASSERT_EQUAL_INT((int)SafetyReason::None, (int)o.reason);
}

void assertBlocked(const SafetyOutput& o, SafetyReason reason) {
  TEST_ASSERT_FALSE(o.allow);
  TEST_ASSERT_EQUAL_STRING(safetyReasonName(reason), safetyReasonName(o.reason));
}

}  // namespace

void setUp() {
  estopCount = 7;  // 0이 아닌 값에서 시작해도 비상 정지가 걸리지 않아야 한다
  clearCount = 3;
  safetyInit(st, estopCount, clearCount);
}

void tearDown() {}

void test_normal_level_requested_allows() {
  arm();
  assertAllowed(step(0.0f, true));
  assertAllowed(step(-5.0f, true));
}

void test_no_request_is_not_allowed_but_not_blocked() {
  const SafetyOutput o = step(0.0f, false);
  TEST_ASSERT_FALSE(o.allow);
  TEST_ASSERT_EQUAL_INT((int)SafetyReason::None, (int)o.reason);
}

void test_boot_with_request_held_needs_release() {
  assertBlocked(step(0.0f, true), SafetyReason::Rearm);
  assertBlocked(step(0.0f, true), SafetyReason::Rearm);
  arm();
  assertAllowed(step(0.0f, true));
}

void test_tilt_trip_boundary() {
  arm();
  assertAllowed(step(40.0f, true));
  assertBlocked(step(40.1f, true), SafetyReason::Tilt);
}

void test_tilt_trip_negative() {
  arm();
  assertAllowed(step(-40.0f, true));
  assertBlocked(step(-40.1f, true), SafetyReason::Tilt);
}

void test_tilt_trips_even_without_request() {
  arm();
  assertBlocked(step(60.0f, false), SafetyReason::Tilt);
  assertBlocked(step(20.0f, true), SafetyReason::Tilt);
}

void test_tilt_latch_and_rearm() {
  arm();
  assertBlocked(step(45.0f, true), SafetyReason::Tilt);
  assertBlocked(step(15.0f, true), SafetyReason::Tilt);   // 돌아와도 래치
  assertBlocked(step(5.0f, true), SafetyReason::Tilt);    // 10° 안이어도 요청 중이면 래치
  assertBlocked(step(15.0f, false), SafetyReason::Tilt);  // 손을 떼도 10° 밖이면 래치
  assertBlocked(step(10.0f, false), SafetyReason::Tilt);  // 10.0°는 아직 밖(< 10°여야 풀림)
  const SafetyOutput released = step(5.0f, false);        // 10° 안 + 손 뗌 → 풀림
  TEST_ASSERT_FALSE(released.allow);
  TEST_ASSERT_EQUAL_INT((int)SafetyReason::None, (int)released.reason);
  assertAllowed(step(5.0f, true));  // 다시 눌러야 돈다
}

void test_sensor_nan_blocks_and_needs_release() {
  arm();
  assertAllowed(step(0.0f, true));
  assertBlocked(step(NAN, true), SafetyReason::Sensor);
  assertBlocked(step(0.0f, true), SafetyReason::Sensor);  // 값이 돌아와도 손 떼기 전엔 막힘
  step(0.0f, false);
  assertAllowed(step(0.0f, true));
}

void test_sensor_imu_fail_blocks_and_needs_release() {
  arm();
  assertBlocked(step(0.0f, true, Mode::Normal, false), SafetyReason::Sensor);
  assertBlocked(step(0.0f, true), SafetyReason::Sensor);
  assertBlocked(step(20.0f, false), SafetyReason::Sensor);  // 같은 재무장 규칙: 10° 밖이면 안 풀림
  step(3.0f, false);
  assertAllowed(step(3.0f, true));
}

void test_sensor_recovering_beyond_trip_becomes_tilt() {
  arm();
  assertBlocked(step(NAN, true), SafetyReason::Sensor);
  assertBlocked(step(50.0f, true), SafetyReason::Tilt);
}

void test_mode_blocks_without_latch() {
  arm();
  assertBlocked(step(0.0f, true, Mode::Wired), SafetyReason::Mode);
  assertAllowed(step(0.0f, true, Mode::Normal));  // 래치 없음: 바로 허용
  assertBlocked(step(0.0f, true, Mode::Charging), SafetyReason::Mode);
  assertAllowed(step(0.0f, true, Mode::Normal));
}

void test_estop_latch_and_clear() {
  arm();
  assertAllowed(step(0.0f, true));
  ++estopCount;
  assertBlocked(step(0.0f, true), SafetyReason::EStop);
  assertBlocked(step(0.0f, false), SafetyReason::EStop);  // 손을 떼도 유지
  assertBlocked(step(0.0f, true, Mode::Wired), SafetyReason::EStop);  // 모드가 바뀌어도 유지
  assertBlocked(step(0.0f, true, Mode::Normal), SafetyReason::EStop);
  ++clearCount;
  assertBlocked(step(0.0f, true), SafetyReason::Rearm);  // 풀렸지만 요청을 한 번 떼야 돈다
  assertBlocked(step(0.0f, true), SafetyReason::Rearm);
  step(0.0f, false);
  assertAllowed(step(0.0f, true));
}

void test_estop_clear_without_request_held() {
  arm();
  ++estopCount;
  assertBlocked(step(0.0f, false), SafetyReason::EStop);
  ++clearCount;
  const SafetyOutput o = step(0.0f, false);
  TEST_ASSERT_FALSE(o.allow);
  TEST_ASSERT_EQUAL_INT((int)SafetyReason::None, (int)o.reason);
  assertAllowed(step(0.0f, true));
}

void test_clear_without_estop_does_nothing() {
  arm();
  ++clearCount;
  assertAllowed(step(0.0f, true));
  ++estopCount;  // 앞선 해제 요청이 "미리 해제"로 남아 있지 않아야 한다
  assertBlocked(step(0.0f, true), SafetyReason::EStop);
}

void test_estop_and_clear_in_same_step_clears() {
  arm();
  ++estopCount;
  ++clearCount;
  assertBlocked(step(0.0f, true), SafetyReason::Rearm);
}

void test_priority_estop_over_tilt() {
  arm();
  ++estopCount;
  assertBlocked(step(50.0f, true), SafetyReason::EStop);
  ++clearCount;
  assertBlocked(step(50.0f, true), SafetyReason::Tilt);  // 비상 정지가 풀리면 아래 래치가 보인다
}

void test_priority_tilt_over_mode() {
  arm();
  assertBlocked(step(50.0f, true, Mode::Charging), SafetyReason::Tilt);
}

void test_reason_names() {
  TEST_ASSERT_EQUAL_STRING("none", safetyReasonName(SafetyReason::None));
  TEST_ASSERT_EQUAL_STRING("mode", safetyReasonName(SafetyReason::Mode));
  TEST_ASSERT_EQUAL_STRING("sensor", safetyReasonName(SafetyReason::Sensor));
  TEST_ASSERT_EQUAL_STRING("tilt", safetyReasonName(SafetyReason::Tilt));
  TEST_ASSERT_EQUAL_STRING("estop", safetyReasonName(SafetyReason::EStop));
  TEST_ASSERT_EQUAL_STRING("rearm", safetyReasonName(SafetyReason::Rearm));
}

void test_clamp_motor() {
  TEST_ASSERT_EQUAL_INT16(0, bala::clampMotor(0, 200));
  TEST_ASSERT_EQUAL_INT16(200, bala::clampMotor(200, 200));
  TEST_ASSERT_EQUAL_INT16(200, bala::clampMotor(201, 200));
  TEST_ASSERT_EQUAL_INT16(-200, bala::clampMotor(-201, 200));
  TEST_ASSERT_EQUAL_INT16(-200, bala::clampMotor(-200, 200));
  TEST_ASSERT_EQUAL_INT16(0, bala::clampMotor(150, -5));  // 음수 상한은 0으로
  TEST_ASSERT_EQUAL_INT16(1023, bala::clampMotor(5000, 5000));  // 상한은 kMotorFullScale로 묶임
  TEST_ASSERT_EQUAL_INT16(-1023, bala::clampMotor(-70000, 5000));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_normal_level_requested_allows);
  RUN_TEST(test_no_request_is_not_allowed_but_not_blocked);
  RUN_TEST(test_boot_with_request_held_needs_release);
  RUN_TEST(test_tilt_trip_boundary);
  RUN_TEST(test_tilt_trip_negative);
  RUN_TEST(test_tilt_trips_even_without_request);
  RUN_TEST(test_tilt_latch_and_rearm);
  RUN_TEST(test_sensor_nan_blocks_and_needs_release);
  RUN_TEST(test_sensor_imu_fail_blocks_and_needs_release);
  RUN_TEST(test_sensor_recovering_beyond_trip_becomes_tilt);
  RUN_TEST(test_mode_blocks_without_latch);
  RUN_TEST(test_estop_latch_and_clear);
  RUN_TEST(test_estop_clear_without_request_held);
  RUN_TEST(test_clear_without_estop_does_nothing);
  RUN_TEST(test_estop_and_clear_in_same_step_clears);
  RUN_TEST(test_priority_estop_over_tilt);
  RUN_TEST(test_priority_tilt_over_mode);
  RUN_TEST(test_reason_names);
  RUN_TEST(test_clamp_motor);
  return UNITY_END();
}
