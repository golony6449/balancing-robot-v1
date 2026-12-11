// 속도·위치 PI 루프(SCRUM-367) PC 단위 테스트. 실행: pio test -d firmware/balance -e native
// 부호 규약(실측 좌표계): 앞 = +, 뒤 = -. 앞으로 달리면 tiltOffsetDeg < 0(목표를 뒤로 눕혀 제동).
#include <unity.h>

#include <cmath>

#include "speed_loop.h"

namespace {

// 표본 1-1·1-2: 앞/뒤 1바퀴/초에서 비례항과 최종 보정 각도의 부호.
void test_forward_and_backward_speed_sign() {
  SpeedLoopState st = {};
  speedLoopReset(st);

  // 앞으로 +380 cps = +1 rev/s → pDeg = -2, 목표 각도를 뒤로 2° 눕힌다.
  const SpeedLoopOutput fwd = speedLoopStep(st, 2.0f, 0.0f, 380.0f, 0.02f);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, fwd.speedRps);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -2.0f, fwd.pDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, fwd.iDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -2.0f, fwd.tiltOffsetDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, st.posRev);

  // 뒤로 -380 cps = -1 rev/s → pDeg = +2, 목표 각도를 앞으로 2° 숙인다.
  const SpeedLoopOutput back = speedLoopStep(st, 2.0f, 0.0f, -380.0f, 0.02f);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -1.0f, back.speedRps);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.0f, back.pDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, back.iDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.0f, back.tiltOffsetDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, st.posRev);
}

// 표본 1-3: 빠른 전진에서도 보정 각도는 ±6°를 넘지 않는다(양방향).
void test_tilt_offset_clamped_to_max() {
  SpeedLoopState st = {};
  speedLoopReset(st);

  const SpeedLoopOutput fwd = speedLoopStep(st, 10.0f, 0.0f, 760.0f, 0.02f);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -20.0f, fwd.pDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -6.0f, fwd.tiltOffsetDeg);

  const SpeedLoopOutput back = speedLoopStep(st, 10.0f, 0.0f, -760.0f, 0.02f);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 20.0f, back.pDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 6.0f, back.tiltOffsetDeg);
}

// 표본 1-4: 계수가 모두 0이면 바퀴가 빨리 굴러도 보정 0, 잔여 위치도 남지 않는다.
// -0.0f가 최종 출력에 남지 않는지도 확인한다.
void test_zero_gains_produce_zero_and_clear_position() {
  SpeedLoopState st = {};
  speedLoopReset(st);
  st.posRev = 1.5f;

  const SpeedLoopOutput out = speedLoopStep(st, 0.0f, 0.0f, 1000.0f, 0.02f);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, out.pDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, out.iDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, out.tiltOffsetDeg);
  TEST_ASSERT_FALSE(std::signbit(out.tiltOffsetDeg));
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, st.posRev);
}

// 표본 1-5: vki=2로 1초 동안 1바퀴 전진하면 posRev=+1, iDeg=-2, tilt=-2.
void test_integral_accumulates_position_and_offsets() {
  SpeedLoopState st = {};
  speedLoopReset(st);

  SpeedLoopOutput out = {};
  for (int i = 0; i < 50; ++i) {
    out = speedLoopStep(st, 0.0f, 2.0f, 380.0f, 0.02f);
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f, st.posRev);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -2.0f, out.iDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-4f, -2.0f, out.tiltOffsetDeg);
}

// 안티와인드업: 출력이 -6°에 포화됐고 속도가 포화를 더 키우는 방향(+)이면 적분을 멈춘다.
void test_anti_windup_freezes_integrator_when_saturated_and_pushing_further() {
  SpeedLoopState st = {};
  speedLoopReset(st);
  st.posRev = 3.0f;  // maxPosRev = 6 / 2 = 3

  SpeedLoopOutput out = {};
  for (int i = 0; i < 10; ++i) {
    out = speedLoopStep(st, 0.0f, 2.0f, 380.0f, 0.02f);
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 3.0f, st.posRev);  // 적분 정지
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -6.0f, out.iDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -6.0f, out.tiltOffsetDeg);
}

// 회복: -6° 포화 상태에서 속도가 반대로 바뀌면 적분을 정상적으로 풀어 위치가 0 쪽으로 간다.
void test_anti_windup_recovers_when_speed_reverses() {
  SpeedLoopState st = {};
  speedLoopReset(st);
  st.posRev = 3.0f;

  // 뒤로 -1 rev/s, dt 0.02 → posRev = 3 - 0.02 = 2.98, iDeg = -5.96.
  const SpeedLoopOutput out = speedLoopStep(st, 0.0f, 2.0f, -380.0f, 0.02f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 2.98f, st.posRev);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -5.96f, out.iDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -5.96f, out.tiltOffsetDeg);
}

// 반대쪽(+6°) 안티와인드업도 대칭으로 동작하고, 회복 방향에서는 적분한다.
void test_anti_windup_symmetric_high_side() {
  SpeedLoopState st = {};
  speedLoopReset(st);
  st.posRev = -3.0f;

  SpeedLoopOutput frozen = {};
  for (int i = 0; i < 5; ++i) {
    frozen = speedLoopStep(st, 0.0f, 2.0f, -380.0f, 0.02f);
  }
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -3.0f, st.posRev);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 6.0f, frozen.iDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 6.0f, frozen.tiltOffsetDeg);

  // 앞으로 +1 rev/s: 포화 상태지만 회복 방향이므로 posRev = -3 + 0.02.
  const SpeedLoopOutput recovered = speedLoopStep(st, 0.0f, 2.0f, 380.0f, 0.02f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, -2.98f, st.posRev);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 5.96f, recovered.iDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 5.96f, recovered.tiltOffsetDeg);
}

// vki=0: 적분을 끄면 잔여 posRev를 즉시 소거하고 비례항만 남긴다.
void test_vki_zero_clears_position() {
  SpeedLoopState st = {};
  speedLoopReset(st);
  st.posRev = 2.5f;

  const SpeedLoopOutput out = speedLoopStep(st, 1.0f, 0.0f, 380.0f, 0.02f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, st.posRev);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.0f, out.iDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -1.0f, out.pDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -1.0f, out.tiltOffsetDeg);
}

// reset(): 적분 위치를 0으로 지운다.
void test_reset_clears_position() {
  SpeedLoopState st = {};
  st.posRev = 1.75f;
  speedLoopReset(st);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, st.posRev);
}

// dt가 0.2초를 넘으면 0.2초로 잘라 적분한다(장시간 지연 방어).
void test_dt_clamped_to_max() {
  SpeedLoopState st = {};
  speedLoopReset(st);

  // vki=1 → maxPosRev=6. dt=5초 요청이지만 실제 적분은 min(5, 0.2) = 0.2초.
  const SpeedLoopOutput out = speedLoopStep(st, 0.0f, 1.0f, 380.0f, 5.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.2f, st.posRev);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -0.2f, out.iDeg);

  // 경계값 0.2초도 그대로 0.2초 적분한다.
  SpeedLoopState edge = {};
  speedLoopReset(edge);
  speedLoopStep(edge, 0.0f, 1.0f, 380.0f, 0.2f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.2f, edge.posRev);
}

// 기존 posRev가 maxPosRev를 넘으면 먼저 클램프한다.
// 속도 0에서는 포화 방향 판정이 서지 않으므로 적분은 0이고 위치만 상한에 붙는다.
void test_existing_position_clamped_before_integration() {
  SpeedLoopState st = {};
  speedLoopReset(st);
  st.posRev = 100.0f;  // maxPosRev = 2 / 2 = 1

  const SpeedLoopOutput out = speedLoopStep(st, 0.0f, 2.0f, 0.0f, 0.02f, 2.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, st.posRev);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -2.0f, out.iDeg);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -2.0f, out.tiltOffsetDeg);
}

// maxTiltDeg 인자는 최종 클램프와 maxPosRev 스케일 모두에 쓰인다.
void test_custom_max_tilt_scales_limit_and_position() {
  SpeedLoopState st = {};
  speedLoopReset(st);

  const SpeedLoopOutput out = speedLoopStep(st, 10.0f, 0.0f, 760.0f, 0.02f, 3.0f);
  TEST_ASSERT_FLOAT_WITHIN(1e-5f, -3.0f, out.tiltOffsetDeg);
}

// 비정상 입력은 state를 바꾸지 않고 전부 0을 돌려준다.
void test_invalid_inputs_return_zero_and_keep_state() {
  struct Case {
    float vkp;
    float vki;
    float cps;
    float dt;
    float maxTilt;
  };
  const Case cases[] = {
      {NAN, 0.0f, 380.0f, 0.02f, 6.0f},       // vkp NaN
      {INFINITY, 0.0f, 380.0f, 0.02f, 6.0f},  // vkp Inf
      {-0.01f, 0.0f, 380.0f, 0.02f, 6.0f},    // vkp 음수
      {2.0f, NAN, 380.0f, 0.02f, 6.0f},       // vki NaN
      {2.0f, INFINITY, 380.0f, 0.02f, 6.0f},  // vki Inf
      {2.0f, -0.01f, 380.0f, 0.02f, 6.0f},    // vki 음수
      {2.0f, 2.0f, NAN, 0.02f, 6.0f},         // 속도 NaN
      {2.0f, 2.0f, INFINITY, 0.02f, 6.0f},    // 속도 Inf
      {2.0f, 2.0f, 380.0f, NAN, 6.0f},        // dt NaN
      {2.0f, 2.0f, 380.0f, INFINITY, 6.0f},   // dt Inf
      {2.0f, 2.0f, 380.0f, 0.0f, 6.0f},       // dt = 0
      {2.0f, 2.0f, 380.0f, -0.02f, 6.0f},     // dt < 0
      {2.0f, 2.0f, 380.0f, 0.02f, NAN},       // maxTilt NaN
      {2.0f, 2.0f, 380.0f, 0.02f, INFINITY},  // maxTilt Inf
      {2.0f, 2.0f, 380.0f, 0.02f, 0.0f},      // maxTilt = 0
      {2.0f, 2.0f, 380.0f, 0.02f, -1.0f},     // maxTilt < 0
  };

  for (const Case& c : cases) {
    SpeedLoopState st = {};
    speedLoopReset(st);
    st.posRev = 1.25f;

    const SpeedLoopOutput out = speedLoopStep(st, c.vkp, c.vki, c.cps, c.dt, c.maxTilt);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, out.speedRps);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, out.pDeg);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, out.iDeg);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, out.tiltOffsetDeg);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.25f, st.posRev);
  }
}

}  // namespace

void setUp() {}
void tearDown() {}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_forward_and_backward_speed_sign);
  RUN_TEST(test_tilt_offset_clamped_to_max);
  RUN_TEST(test_zero_gains_produce_zero_and_clear_position);
  RUN_TEST(test_integral_accumulates_position_and_offsets);
  RUN_TEST(test_anti_windup_freezes_integrator_when_saturated_and_pushing_further);
  RUN_TEST(test_anti_windup_recovers_when_speed_reverses);
  RUN_TEST(test_anti_windup_symmetric_high_side);
  RUN_TEST(test_vki_zero_clears_position);
  RUN_TEST(test_reset_clears_position);
  RUN_TEST(test_dt_clamped_to_max);
  RUN_TEST(test_existing_position_clamped_before_integration);
  RUN_TEST(test_custom_max_tilt_scales_limit_and_position);
  RUN_TEST(test_invalid_inputs_return_zero_and_keep_state);
  return UNITY_END();
}
