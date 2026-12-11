// 바퀴 속도 계산(SCRUM-366) PC 단위 테스트. 실행: pio test -d firmware/balance -e native
// 부호 규약: 앞으로 굴리면 엔코더 +, 속도 +(cps). 뒤로 굴리면 -.
#include <unity.h>

#include <cmath>
#include <stdint.h>

#include "wheel_speed.h"

namespace {

// 실제 표본 예시 1: 첫 읽기는 기준점만 잡고 속도는 0이어야 한다(부팅 직후 스파이크 방지).
void test_first_sample_initializes_without_spike() {
  WheelSpeedState st = {};
  wheelSpeedReset(st);
  const WheelSpeedOutput out = wheelSpeedStep(st, 3872, 3872, 0.02f);
  TEST_ASSERT_FALSE(out.valid);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, out.rawLeftCps);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, out.rawRightCps);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, out.rawAvgCps);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, out.filteredCps);
}

// 실제 표본 예시 2·3: 앞으로 +20카운트/0.02초 = +1000 cps, 뒤로 -10카운트/0.02초 = -500 cps.
void test_forward_and_backward_raw_speed() {
  WheelSpeedState st = {};
  wheelSpeedReset(st);
  wheelSpeedStep(st, 3872, 3872, 0.02f);
  const WheelSpeedOutput fwd = wheelSpeedStep(st, 3892, 3892, 0.02f, 0.7f);
  TEST_ASSERT_TRUE(fwd.valid);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 1000.0f, fwd.rawLeftCps);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 1000.0f, fwd.rawRightCps);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 1000.0f, fwd.rawAvgCps);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 300.0f, fwd.filteredCps);

  wheelSpeedReset(st);
  wheelSpeedStep(st, 100, 100, 0.02f);
  const WheelSpeedOutput back = wheelSpeedStep(st, 90, 90, 0.02f, 0.0f);
  TEST_ASSERT_TRUE(back.valid);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, -500.0f, back.rawAvgCps);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, -500.0f, back.filteredCps);
}

// 좌우가 다르면 원시 평균은 두 값의 산술 평균이다: +20, +10 / 0.02초 → 1000, 500, 평균 750.
void test_left_right_average_speed() {
  WheelSpeedState st = {};
  wheelSpeedReset(st);
  wheelSpeedStep(st, 0, 0, 0.02f);
  const WheelSpeedOutput out = wheelSpeedStep(st, 20, 10, 0.02f);
  TEST_ASSERT_TRUE(out.valid);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 1000.0f, out.rawLeftCps);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 500.0f, out.rawRightCps);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 750.0f, out.rawAvgCps);
}

// alpha=0.7: 계단 입력(+1000)에 지수적으로 수렴한다. 1틱 300, 2틱 510. alpha=0이면 원시값과 같다.
void test_ema_smoothing_converges_and_alpha_zero_bypasses() {
  WheelSpeedState st = {};
  wheelSpeedReset(st);
  wheelSpeedStep(st, 0, 0, 0.02f);
  const WheelSpeedOutput t1 = wheelSpeedStep(st, 20, 20, 0.02f, 0.7f);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 300.0f, t1.filteredCps);
  const WheelSpeedOutput t2 = wheelSpeedStep(st, 40, 40, 0.02f, 0.7f);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 510.0f, t2.filteredCps);

  WheelSpeedOutput last = t2;
  for (int i = 0; i < 200; ++i) {
    last = wheelSpeedStep(st, 40 + 20 * (i + 1), 40 + 20 * (i + 1), 0.02f, 0.7f);
  }
  TEST_ASSERT_FLOAT_WITHIN(1.0f, 1000.0f, last.filteredCps);

  // alpha=0이면 필터를 끄고 원시 평균을 그대로 낸다.
  WheelSpeedState bypass = {};
  wheelSpeedReset(bypass);
  wheelSpeedStep(bypass, 0, 0, 0.02f, 0.0f);
  const WheelSpeedOutput b = wheelSpeedStep(bypass, 20, 20, 0.02f, 0.0f);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, b.rawAvgCps, b.filteredCps);
}

// alpha 정규화: NaN → 0.7, 음수 → 0(필터 끔), 1.5 → 0.999.
// 기준 필터값 300을 만든 뒤 같은 원시값(1000)으로 한 틱 더 넣어 실제 쓰인 alpha를 역산한다.
void test_alpha_out_of_range_and_nan_normalized() {
  WheelSpeedState st = {};
  wheelSpeedReset(st);
  wheelSpeedStep(st, 0, 0, 0.02f);
  wheelSpeedStep(st, 20, 20, 0.02f, 0.7f);  // filteredCps = 300
  WheelSpeedState saved = st;

  const WheelSpeedOutput nanCase = wheelSpeedStep(st, 40, 40, 0.02f, NAN);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 510.0f, nanCase.filteredCps);  // 0.7*300 + 0.3*1000

  st = saved;
  const WheelSpeedOutput negCase = wheelSpeedStep(st, 40, 40, 0.02f, -0.5f);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 1000.0f, negCase.filteredCps);  // alpha=0

  st = saved;
  const WheelSpeedOutput bigCase = wheelSpeedStep(st, 40, 40, 0.02f, 1.5f);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 300.7f, bigCase.filteredCps);  // 0.999*300 + 0.001*1000
}

// int32 경계 랩어라운드: INT32_MAX → INT32_MIN 은 +1, INT32_MIN → INT32_MAX 은 -1 카운트다.
// 0.02초면 +50 cps, -50 cps. 부호 있는 오버플로(UB) 없이 계산돼야 한다.
void test_int32_wraparound_delta_safe() {
  WheelSpeedState st = {};
  wheelSpeedReset(st);
  wheelSpeedStep(st, INT32_MAX, INT32_MAX, 0.02f);
  const WheelSpeedOutput up = wheelSpeedStep(st, INT32_MIN, INT32_MIN, 0.02f, 0.0f);
  TEST_ASSERT_TRUE(up.valid);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 50.0f, up.rawLeftCps);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 50.0f, up.rawRightCps);

  wheelSpeedReset(st);
  wheelSpeedStep(st, INT32_MIN, INT32_MIN, 0.02f);
  const WheelSpeedOutput down = wheelSpeedStep(st, INT32_MAX, INT32_MAX, 0.02f, 0.0f);
  TEST_ASSERT_TRUE(down.valid);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, -50.0f, down.rawLeftCps);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, -50.0f, down.rawRightCps);
}

// 비정상 dt(0, 음수, 1ms 미만, NaN, Inf)는 valid=false이고 기준점·필터를 바꾸지 않는다.
// 확인: 이후 정상 틱이 방금 버린 (100,100)이 아니라 원래 기준 (20,20)에서 차분한다.
void test_invalid_small_or_nan_dt_preserves_state() {
  WheelSpeedState st = {};
  wheelSpeedReset(st);
  wheelSpeedStep(st, 0, 0, 0.02f);
  wheelSpeedStep(st, 20, 20, 0.02f, 0.7f);  // filteredCps = 300, prev = (20,20)

  const float badDts[] = {0.0f, -0.02f, 0.0005f, NAN, INFINITY};
  for (float dt : badDts) {
    const WheelSpeedOutput bad = wheelSpeedStep(st, 100, 100, dt, 0.7f);
    TEST_ASSERT_FALSE(bad.valid);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, 300.0f, bad.filteredCps);
  }

  const WheelSpeedOutput next = wheelSpeedStep(st, 40, 40, 0.02f, 0.0f);
  TEST_ASSERT_TRUE(next.valid);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 1000.0f, next.rawAvgCps);  // (40-20)/0.02
}

// 500ms 초과 dt(장시간 I2C 단절): 기준점을 현재 값으로 옮기고 필터를 비운다.
// 확인: 다음 정상 틱이 단절 전 값(3872)과 차분하지 않아 스파이크가 없다.
void test_large_dt_reinitializes_baseline_and_clears_filter() {
  WheelSpeedState st = {};
  wheelSpeedReset(st);
  wheelSpeedStep(st, 3872, 3872, 0.02f);
  wheelSpeedStep(st, 3892, 3892, 0.02f, 0.7f);  // filteredCps = 300

  const WheelSpeedOutput gap = wheelSpeedStep(st, 4000, 4000, 0.6f, 0.7f);
  TEST_ASSERT_FALSE(gap.valid);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, gap.filteredCps);
  TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.0f, gap.rawAvgCps);

  const WheelSpeedOutput after = wheelSpeedStep(st, 4010, 4010, 0.02f, 0.7f);
  TEST_ASSERT_TRUE(after.valid);
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 500.0f, after.rawAvgCps);   // (4010-4000)/0.02, 스파이크 없음
  TEST_ASSERT_FLOAT_WITHIN(0.5f, 150.0f, after.filteredCps);  // 필터는 0에서 다시 시작
}

}  // namespace

void setUp() {}
void tearDown() {}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_first_sample_initializes_without_spike);
  RUN_TEST(test_forward_and_backward_raw_speed);
  RUN_TEST(test_left_right_average_speed);
  RUN_TEST(test_ema_smoothing_converges_and_alpha_zero_bypasses);
  RUN_TEST(test_alpha_out_of_range_and_nan_normalized);
  RUN_TEST(test_int32_wraparound_delta_safe);
  RUN_TEST(test_invalid_small_or_nan_dt_preserves_state);
  RUN_TEST(test_large_dt_reinitializes_baseline_and_clears_filter);
  return UNITY_END();
}
