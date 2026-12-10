// 각도 PID(SCRUM-364) PC 단위 테스트. 실행: pio test -d firmware/balance -e native
// 부호 규약: 제어기 내부는 앞 = +, 뒤 = -. 보드 쓰기 직전에만 반전한다(anglePidToMotorBoardCmd).
#include <unity.h>

#include <cmath>
#include <stdint.h>

#include "angle_pid.h"
#include "bala_motor.h"
#include "pid_params.h"

namespace {

PidParams makeParams(float kp, float ki, float kd, float targetDeg) {
  PidParams p = pidParamsDefault();
  p.kp = kp;
  p.ki = ki;
  p.kd = kd;
  p.targetDeg = targetDeg;
  return p;
}

// 실제 표본 예시 3: 계수가 모두 0(NVS 기본값)이면 어떤 각도·각속도에서도 출력은 0이다.
void test_zero_gains_return_zero() {
  AnglePidState st = {};
  anglePidReset(st);
  const PidParams p = makeParams(0.0f, 0.0f, 0.0f, 0.0f);
  const AnglePidOutput out = anglePidStep(st, p, 5.0f, 0.0f, 0.005f, 200);
  TEST_ASSERT_EQUAL_INT16(0, out.forwardCmd);
  TEST_ASSERT_EQUAL_INT16(0, anglePidToMotorBoardCmd(out.forwardCmd));

  const AnglePidOutput out2 = anglePidStep(st, p, -40.0f, 120.0f, 0.005f, 200);
  TEST_ASSERT_EQUAL_INT16(0, out2.forwardCmd);
  TEST_ASSERT_EQUAL_INT16(0, anglePidToMotorBoardCmd(out2.forwardCmd));
}

void test_p_term_sign_and_target_offset() {
  AnglePidState st = {};
  anglePidReset(st);
  const PidParams p = makeParams(10.0f, 0.0f, 0.0f, 0.0f);

  // 앞으로 +5° 기울면 error=+5 → 앞(+)으로 굴러 받친다. 보드에는 -50을 보낸다.
  const AnglePidOutput fwd = anglePidStep(st, p, 5.0f, 0.0f, 0.005f, 200);
  TEST_ASSERT_EQUAL_FLOAT(50.0f, fwd.p);
  TEST_ASSERT_EQUAL_INT16(50, fwd.forwardCmd);
  TEST_ASSERT_EQUAL_INT16(-50, anglePidToMotorBoardCmd(fwd.forwardCmd));

  // 뒤로 -5° 기울면 반대 방향이다.
  const AnglePidOutput back = anglePidStep(st, p, -5.0f, 0.0f, 0.005f, 200);
  TEST_ASSERT_EQUAL_INT16(-50, back.forwardCmd);
  TEST_ASSERT_EQUAL_INT16(50, anglePidToMotorBoardCmd(back.forwardCmd));

  // 목표각 +2°에서 +5°면 error=+3 → 30.
  const PidParams offset = makeParams(10.0f, 0.0f, 0.0f, 2.0f);
  const AnglePidOutput off = anglePidStep(st, offset, 5.0f, 0.0f, 0.005f, 200);
  TEST_ASSERT_EQUAL_FLOAT(30.0f, off.p);
  TEST_ASSERT_EQUAL_INT16(30, off.forwardCmd);
}

void test_d_term_braking_and_no_derivative_kick() {
  AnglePidState st = {};
  anglePidReset(st);
  const PidParams p = makeParams(10.0f, 0.0f, 0.5f, 0.0f);

  // 앞으로 +5°에서 0°쪽으로 -60°/s로 돌아오는 중: d=-30이 출력을 줄여 브레이크가 된다.
  const AnglePidOutput out = anglePidStep(st, p, 5.0f, -60.0f, 0.005f, 200);
  TEST_ASSERT_EQUAL_FLOAT(50.0f, out.p);
  TEST_ASSERT_EQUAL_FLOAT(-30.0f, out.d);
  TEST_ASSERT_EQUAL_FLOAT(20.0f, out.total);
  TEST_ASSERT_EQUAL_INT16(20, out.forwardCmd);
  TEST_ASSERT_EQUAL_INT16(-20, anglePidToMotorBoardCmd(out.forwardCmd));

  // targetDeg만 바꿔도 D항은 자이로 각속도 그대로라 변하지 않는다(미분 킥 없음).
  const PidParams moved = makeParams(10.0f, 0.0f, 0.5f, 3.0f);
  const AnglePidOutput kick = anglePidStep(st, moved, 5.0f, -60.0f, 0.005f, 200);
  TEST_ASSERT_EQUAL_FLOAT(-30.0f, kick.d);
}

void test_i_term_accumulates_and_resets() {
  AnglePidState st = {};
  anglePidReset(st);
  const PidParams p = makeParams(0.0f, 20.0f, 0.0f, 0.0f);

  AnglePidOutput out = {};
  for (int k = 0; k < 10; ++k) {
    out = anglePidStep(st, p, 2.0f, 0.0f, 0.005f, 200);
  }
  // 10번 적분: integral = 10 × 2.0 × 0.005 = 0.1, i = ki × integral = 20 × 0.1 = 2.0
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.1f, st.integral);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 2.0f, out.i);
  TEST_ASSERT_EQUAL_INT16(2, out.forwardCmd);

  anglePidReset(st);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, st.integral);
  // 리셋 뒤 한 번 호출하면 적분은 0에서 새로 시작한다: 2.0 × 0.005 = 0.01
  const AnglePidOutput again = anglePidStep(st, p, 2.0f, 0.0f, 0.005f, 200);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.01f, st.integral);
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 0.2f, again.i);
}

void test_output_clamp_and_anti_windup() {
  // (a) 출력 포화 중 오차가 포화를 키우는 방향이면 적분을 쌓지 않는다.
  AnglePidState st = {};
  anglePidReset(st);
  const PidParams hard = makeParams(100.0f, 50.0f, 0.0f, 0.0f);
  AnglePidOutput out = {};
  for (int k = 0; k < 5; ++k) {
    out = anglePidStep(st, hard, 10.0f, 0.0f, 0.01f, 200);
  }
  TEST_ASSERT_EQUAL_INT16(200, out.forwardCmd);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, st.integral);

  // (b) 적분 항은 |ki × integral| <= outputLimit 안에 머문다.
  anglePidReset(st);
  const PidParams iOnly = makeParams(0.0f, 100.0f, 0.0f, 0.0f);
  for (int k = 0; k < 20; ++k) {
    out = anglePidStep(st, iOnly, 10.0f, 0.0f, 0.1f, 200);
    TEST_ASSERT_TRUE(std::fabs(out.i) <= 200.0f + 1e-3f);
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.0f, st.integral);  // 상한 = 200 / 100
  TEST_ASSERT_FLOAT_WITHIN(1e-3f, 200.0f, out.i);

  // (c) 포화 상태에서도 반대 방향 오차는 적분을 정상적으로 줄인다.
  out = anglePidStep(st, iOnly, -2.0f, 0.0f, 0.1f, 200);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.8f, st.integral);
}

void test_ki_zero_clears_integral() {
  AnglePidState st = {};
  anglePidReset(st);
  const PidParams on = makeParams(0.0f, 10.0f, 0.0f, 0.0f);
  for (int k = 0; k < 10; ++k) {
    anglePidStep(st, on, 2.0f, 0.0f, 0.1f, 200);
  }
  TEST_ASSERT_TRUE(st.integral > 0.0f);

  // ki를 0으로 내린 한 틱: 잔여 적분을 지우고 i=0이다.
  const PidParams off = makeParams(0.0f, 0.0f, 0.0f, 0.0f);
  const AnglePidOutput offOut = anglePidStep(st, off, 2.0f, 0.0f, 0.1f, 200);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, st.integral);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, offOut.i);

  // 다시 ki>0으로 올려도 이전 적분이 남지 않는다(오차 0이면 i도 0).
  const AnglePidOutput back = anglePidStep(st, on, 0.0f, 0.0f, 0.1f, 200);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, back.i);
}

void test_invalid_inputs_and_large_dt_guard() {
  const PidParams good = makeParams(10.0f, 10.0f, 0.5f, 0.0f);
  const float nanF = std::nanf("");
  const float infF = INFINITY;

  // 비정상 입력이면 출력 0이고, 기존 적분 0.5는 그대로 남는다(상태 미변경).
  struct Case {
    float angle;
    float rate;
    float dt;
    PidParams p;
    int16_t limit;
  };
  PidParams nanKp = good;
  nanKp.kp = nanF;
  PidParams infKi = good;
  infKi.ki = infF;
  PidParams nanKd = good;
  nanKd.kd = nanF;
  PidParams nanTarget = good;
  nanTarget.targetDeg = nanF;
  const Case cases[] = {
      {nanF, 0.0f, 0.005f, good, 200},   // 각도 NaN
      {1.0f, infF, 0.005f, good, 200},   // 각속도 Inf
      {1.0f, 0.0f, nanF, good, 200},     // dt NaN
      {1.0f, 0.0f, 0.0f, good, 200},     // dt = 0
      {1.0f, 0.0f, -0.01f, good, 200},   // dt < 0
      {1.0f, 0.0f, 0.005f, nanKp, 200},  // kp NaN
      {1.0f, 0.0f, 0.005f, infKi, 200},  // ki Inf
      {1.0f, 0.0f, 0.005f, nanKd, 200},  // kd NaN
      {1.0f, 0.0f, 0.005f, nanTarget, 200},  // targetDeg NaN
      {1.0f, 0.0f, 0.005f, good, 0},     // outputLimit = 0
      {1.0f, 0.0f, 0.005f, good, -5},    // outputLimit < 0
  };
  for (const Case& c : cases) {
    AnglePidState st = {};
    st.integral = 0.5f;
    const AnglePidOutput out = anglePidStep(st, c.p, c.angle, c.rate, c.dt, c.limit);
    TEST_ASSERT_EQUAL_INT16(0, out.forwardCmd);
    TEST_ASSERT_EQUAL_FLOAT(0.5f, st.integral);
  }

  // 과대 dt(5초)는 kAnglePidMaxDtSec(0.1초)로 잘려 적분이 폭주하지 않는다.
  const PidParams iOnly = makeParams(0.0f, 10.0f, 0.0f, 0.0f);
  AnglePidState big = {};
  anglePidReset(big);
  anglePidStep(big, iOnly, 1.0f, 0.0f, 5.0f, 200);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, kAnglePidMaxDtSec, big.integral);
}

void test_motor_board_sign_conversion() {
  TEST_ASSERT_EQUAL_INT16(-50, anglePidToMotorBoardCmd(50));
  TEST_ASSERT_EQUAL_INT16(50, anglePidToMotorBoardCmd(-50));
  TEST_ASSERT_EQUAL_INT16(0, anglePidToMotorBoardCmd(0));
  // int16 최소값의 부호 반전은 오버플로하므로 최대값으로 막는다.
  TEST_ASSERT_EQUAL_INT16(INT16_MAX, anglePidToMotorBoardCmd(INT16_MIN));
}

}  // namespace

void setUp() {}
void tearDown() {}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_zero_gains_return_zero);
  RUN_TEST(test_p_term_sign_and_target_offset);
  RUN_TEST(test_d_term_braking_and_no_derivative_kick);
  RUN_TEST(test_i_term_accumulates_and_resets);
  RUN_TEST(test_output_clamp_and_anti_windup);
  RUN_TEST(test_ki_zero_clears_integral);
  RUN_TEST(test_invalid_inputs_and_large_dt_guard);
  RUN_TEST(test_motor_board_sign_conversion);
  return UNITY_END();
}
