// 밸런싱 토글 상태 머신(SCRUM-365) PC 단위 테스트. 실행: pio test -e native
#include <unity.h>

#include "bala_motor.h"
#include "balance_toggle.h"

namespace {

BalanceToggleState st;

BalanceToggleInput baseInput() {
  BalanceToggleInput in = {};
  in.mode = Mode::Normal;
  in.safetyReason = SafetyReason::None;
  in.motorRunning = false;
  in.estopLatched = false;
  in.aPressed = false;
  in.aClicked = false;
  in.aHold = false;
  in.bPressed = false;
  in.cPressed = false;
  return in;
}

BalanceToggleOutput enableBalance() {
  BalanceToggleInput press = baseInput();
  press.aPressed = true;
  balanceToggleStep(st, press);

  BalanceToggleInput hold = baseInput();
  hold.aHold = true;
  return balanceToggleStep(st, hold);
}

}  // namespace

void setUp() { balanceToggleInit(st); }

void tearDown() {}

// 1. 정상 대기에서 A 길게(aPressed -> aHold) -> enabled=true, stateChanged=true, toggleScreen=false.
void test_normal_a_hold_enables_balance() {
  BalanceToggleInput press = baseInput();
  press.aPressed = true;
  const BalanceToggleOutput o1 = balanceToggleStep(st, press);
  TEST_ASSERT_FALSE(o1.enabled);
  TEST_ASSERT_FALSE(o1.triggerEstop);
  TEST_ASSERT_FALSE(o1.toggleScreen);
  TEST_ASSERT_FALSE(o1.stateChanged);

  BalanceToggleInput hold = baseInput();
  hold.aHold = true;
  const BalanceToggleOutput o2 = balanceToggleStep(st, hold);
  TEST_ASSERT_TRUE(o2.enabled);
  TEST_ASSERT_FALSE(o2.triggerEstop);
  TEST_ASSERT_FALSE(o2.toggleScreen);
  TEST_ASSERT_TRUE(o2.stateChanged);
}

// 2. 켜진 뒤 손을 떼고 시간이 지나도 enabled=true 유지.
void test_stays_enabled_after_release() {
  const BalanceToggleOutput on = enableBalance();
  TEST_ASSERT_TRUE(on.enabled);

  for (int i = 0; i < 10; ++i) {
    BalanceToggleInput idle = baseInput();
    idle.motorRunning = true;
    const BalanceToggleOutput out = balanceToggleStep(st, idle);
    TEST_ASSERT_TRUE(out.enabled);
    TEST_ASSERT_FALSE(out.triggerEstop);
    TEST_ASSERT_FALSE(out.toggleScreen);
    TEST_ASSERT_FALSE(out.stateChanged);
  }

  // hold 뒤 release에서 aClicked가 들어와도 화면은 토글되지 않고 enabled 유지.
  BalanceToggleInput strayClick = baseInput();
  strayClick.motorRunning = true;
  strayClick.aClicked = true;
  const BalanceToggleOutput after = balanceToggleStep(st, strayClick);
  TEST_ASSERT_TRUE(after.enabled);
  TEST_ASSERT_FALSE(after.toggleScreen);
  TEST_ASSERT_FALSE(after.triggerEstop);
}

// 3. 도는 중 A 누름 -> triggerEstop=true, enabled=false; 이어서 aClicked/aHold 와도 오동작 없음.
void test_running_a_press_triggers_estop_and_blocks_click_and_hold() {
  TEST_ASSERT_TRUE(enableBalance().enabled);

  BalanceToggleInput aPress = baseInput();
  aPress.motorRunning = true;
  aPress.aPressed = true;
  const BalanceToggleOutput stop = balanceToggleStep(st, aPress);
  TEST_ASSERT_TRUE(stop.triggerEstop);
  TEST_ASSERT_FALSE(stop.enabled);
  TEST_ASSERT_FALSE(stop.toggleScreen);
  TEST_ASSERT_TRUE(stop.stateChanged);

  // 바로 떼어 aClicked가 와도 화면 토글 안 됨.
  BalanceToggleInput click = baseInput();
  click.estopLatched = true;
  click.safetyReason = SafetyReason::EStop;
  click.aClicked = true;
  const BalanceToggleOutput oClick = balanceToggleStep(st, click);
  TEST_ASSERT_FALSE(oClick.toggleScreen);
  TEST_ASSERT_FALSE(oClick.enabled);
  TEST_ASSERT_FALSE(oClick.triggerEstop);

  // 계속 누르고 있어 aHold가 와도(설령 estop이 풀린 상태라도) 밸런싱 재시작 안 됨.
  BalanceToggleInput hold = baseInput();
  hold.aHold = true;
  const BalanceToggleOutput oHold = balanceToggleStep(st, hold);
  TEST_ASSERT_FALSE(oHold.enabled);
  TEST_ASSERT_FALSE(oHold.toggleScreen);
  TEST_ASSERT_FALSE(oHold.triggerEstop);
}

// 4. 도는 중 B 또는 C 누름 -> triggerEstop=true, enabled=false.
void test_running_b_or_c_press_triggers_estop() {
  TEST_ASSERT_TRUE(enableBalance().enabled);
  BalanceToggleInput bPress = baseInput();
  bPress.motorRunning = true;
  bPress.bPressed = true;
  const BalanceToggleOutput outB = balanceToggleStep(st, bPress);
  TEST_ASSERT_TRUE(outB.triggerEstop);
  TEST_ASSERT_FALSE(outB.enabled);
  TEST_ASSERT_TRUE(outB.stateChanged);

  balanceToggleInit(st);
  TEST_ASSERT_TRUE(enableBalance().enabled);
  BalanceToggleInput cPress = baseInput();
  cPress.motorRunning = true;
  cPress.cPressed = true;
  const BalanceToggleOutput outC = balanceToggleStep(st, cPress);
  TEST_ASSERT_TRUE(outC.triggerEstop);
  TEST_ASSERT_FALSE(outC.enabled);
  TEST_ASSERT_TRUE(outC.stateChanged);
}

// 5. 비상 정지 해제(estopLatched=false) 뒤에도 enabled=false 유지(저절로 재기동 안 됨).
void test_estop_clear_does_not_auto_restart() {
  TEST_ASSERT_TRUE(enableBalance().enabled);

  BalanceToggleInput stop = baseInput();
  stop.motorRunning = true;
  stop.cPressed = true;
  TEST_ASSERT_TRUE(balanceToggleStep(st, stop).triggerEstop);

  // 래치 유지 중 A를 눌러도 무장되지 않아야 한다.
  BalanceToggleInput latchedPress = baseInput();
  latchedPress.estopLatched = true;
  latchedPress.safetyReason = SafetyReason::EStop;
  latchedPress.aPressed = true;
  const BalanceToggleOutput oLatched = balanceToggleStep(st, latchedPress);
  TEST_ASSERT_FALSE(oLatched.enabled);
  TEST_ASSERT_FALSE(oLatched.triggerEstop);

  // 비상 정지 해제 뒤에도 자동으로 켜지지 않는다.
  BalanceToggleInput cleared = baseInput();
  const BalanceToggleOutput oCleared = balanceToggleStep(st, cleared);
  TEST_ASSERT_FALSE(oCleared.enabled);
  TEST_ASSERT_FALSE(oCleared.stateChanged);

  // 래치 중 눌렀던 A에서 aHold가 오더라도 켜지지 않는다.
  BalanceToggleInput holdAfterClear = baseInput();
  holdAfterClear.aHold = true;
  TEST_ASSERT_FALSE(balanceToggleStep(st, holdAfterClear).enabled);
}

// 6. 기울기/센서/재무장 래치 발생 시 즉시 enabled=false 해제, None 복귀 시에도 유지.
void test_tilt_or_sensor_latch_disables_and_no_auto_restart() {
  // Tilt 래치
  TEST_ASSERT_TRUE(enableBalance().enabled);
  BalanceToggleInput tilt = baseInput();
  tilt.safetyReason = SafetyReason::Tilt;
  const BalanceToggleOutput oTilt = balanceToggleStep(st, tilt);
  TEST_ASSERT_FALSE(oTilt.enabled);
  TEST_ASSERT_TRUE(oTilt.stateChanged);

  const BalanceToggleOutput afterTilt = balanceToggleStep(st, baseInput());
  TEST_ASSERT_FALSE(afterTilt.enabled);
  TEST_ASSERT_FALSE(afterTilt.stateChanged);

  // Sensor 래치
  TEST_ASSERT_TRUE(enableBalance().enabled);
  BalanceToggleInput sensor = baseInput();
  sensor.safetyReason = SafetyReason::Sensor;
  const BalanceToggleOutput oSensor = balanceToggleStep(st, sensor);
  TEST_ASSERT_FALSE(oSensor.enabled);
  TEST_ASSERT_TRUE(oSensor.stateChanged);

  const BalanceToggleOutput afterSensor = balanceToggleStep(st, baseInput());
  TEST_ASSERT_FALSE(afterSensor.enabled);
  TEST_ASSERT_FALSE(afterSensor.stateChanged);

  // Rearm 상태
  TEST_ASSERT_TRUE(enableBalance().enabled);
  BalanceToggleInput rearm = baseInput();
  rearm.safetyReason = SafetyReason::Rearm;
  const BalanceToggleOutput oRearm = balanceToggleStep(st, rearm);
  TEST_ASSERT_FALSE(oRearm.enabled);
  TEST_ASSERT_TRUE(oRearm.stateChanged);
}

// 7. USB 연결(Charging/Wired) 시 즉시 해제, Normal 복귀 시에도 유지; 비NORMAL에서 A 길게도 차단.
void test_non_normal_mode_disables_and_blocks_start() {
  // Charging 전환 시 해제 + Normal 복귀 후 유지
  TEST_ASSERT_TRUE(enableBalance().enabled);
  BalanceToggleInput chg = baseInput();
  chg.mode = Mode::Charging;
  const BalanceToggleOutput oChg = balanceToggleStep(st, chg);
  TEST_ASSERT_FALSE(oChg.enabled);
  TEST_ASSERT_TRUE(oChg.stateChanged);

  const BalanceToggleOutput backFromChg = balanceToggleStep(st, baseInput());
  TEST_ASSERT_FALSE(backFromChg.enabled);
  TEST_ASSERT_FALSE(backFromChg.stateChanged);

  // Wired 전환 시 해제 + Normal 복귀 후 유지
  TEST_ASSERT_TRUE(enableBalance().enabled);
  BalanceToggleInput wired = baseInput();
  wired.mode = Mode::Wired;
  const BalanceToggleOutput oWired = balanceToggleStep(st, wired);
  TEST_ASSERT_FALSE(oWired.enabled);
  TEST_ASSERT_TRUE(oWired.stateChanged);

  const BalanceToggleOutput backFromWired = balanceToggleStep(st, baseInput());
  TEST_ASSERT_FALSE(backFromWired.enabled);
  TEST_ASSERT_FALSE(backFromWired.stateChanged);

  // Charging 상태에서 A 길게 눌러도 켜지지 않음
  BalanceToggleInput chgPress = baseInput();
  chgPress.mode = Mode::Charging;
  chgPress.aPressed = true;
  balanceToggleStep(st, chgPress);
  BalanceToggleInput chgHold = baseInput();
  chgHold.mode = Mode::Charging;
  chgHold.aHold = true;
  const BalanceToggleOutput oChgHold = balanceToggleStep(st, chgHold);
  TEST_ASSERT_FALSE(oChgHold.enabled);
  TEST_ASSERT_FALSE(oChgHold.toggleScreen);

  // Wired 상태에서 A 길게 눌러도 켜지지 않음
  BalanceToggleInput wiredPress = baseInput();
  wiredPress.mode = Mode::Wired;
  wiredPress.aPressed = true;
  balanceToggleStep(st, wiredPress);
  BalanceToggleInput wiredHold = baseInput();
  wiredHold.mode = Mode::Wired;
  wiredHold.aHold = true;
  const BalanceToggleOutput oWiredHold = balanceToggleStep(st, wiredHold);
  TEST_ASSERT_FALSE(oWiredHold.enabled);
  TEST_ASSERT_FALSE(oWiredHold.toggleScreen);
}

// 8. 정지 상태에서 A 짧게(aPressed -> aClicked) -> toggleScreen=true, enabled=false.
void test_idle_a_click_toggles_screen_only() {
  BalanceToggleInput press = baseInput();
  press.aPressed = true;
  const BalanceToggleOutput o1 = balanceToggleStep(st, press);
  TEST_ASSERT_FALSE(o1.toggleScreen);
  TEST_ASSERT_FALSE(o1.enabled);

  BalanceToggleInput click = baseInput();
  click.aClicked = true;
  const BalanceToggleOutput o2 = balanceToggleStep(st, click);
  TEST_ASSERT_TRUE(o2.toggleScreen);
  TEST_ASSERT_FALSE(o2.enabled);
  TEST_ASSERT_FALSE(o2.triggerEstop);
  TEST_ASSERT_FALSE(o2.stateChanged);

  // Wired 모드에서도 정지 중 A 짧게 클릭은 화면 토글이 된다.
  BalanceToggleInput wiredPress = baseInput();
  wiredPress.mode = Mode::Wired;
  wiredPress.aPressed = true;
  balanceToggleStep(st, wiredPress);
  BalanceToggleInput wiredClick = baseInput();
  wiredClick.mode = Mode::Wired;
  wiredClick.aClicked = true;
  const BalanceToggleOutput o3 = balanceToggleStep(st, wiredClick);
  TEST_ASSERT_TRUE(o3.toggleScreen);
  TEST_ASSERT_FALSE(o3.enabled);
}

// 9. 모터 출력 상한이 SCRUM-365 요구치(600)로 상향됐는지 확인.
void test_motor_limit_is_600() {
  TEST_ASSERT_EQUAL_INT16(600, bala::kMotorLimit);
  TEST_ASSERT_EQUAL_INT16(600, bala::clampMotor(700, bala::kMotorLimit));
  TEST_ASSERT_EQUAL_INT16(-600, bala::clampMotor(-700, bala::kMotorLimit));
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_normal_a_hold_enables_balance);
  RUN_TEST(test_stays_enabled_after_release);
  RUN_TEST(test_running_a_press_triggers_estop_and_blocks_click_and_hold);
  RUN_TEST(test_running_b_or_c_press_triggers_estop);
  RUN_TEST(test_estop_clear_does_not_auto_restart);
  RUN_TEST(test_tilt_or_sensor_latch_disables_and_no_auto_restart);
  RUN_TEST(test_non_normal_mode_disables_and_blocks_start);
  RUN_TEST(test_idle_a_click_toggles_screen_only);
  RUN_TEST(test_motor_limit_is_600);
  return UNITY_END();
}
