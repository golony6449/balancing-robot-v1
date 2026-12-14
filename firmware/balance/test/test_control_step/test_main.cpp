// 제어 한 틱(control_step, SCRUM-454) PC 단위 테스트. 실행: pio test -d firmware/balance -e native
// 가짜 하드웨어(FakeHw)로 IMU 샘플·잠금·쓰기·엔코더 결과를 넣고, 받은 모터 명령을 기록해 확인한다.
// 부호(실측): 앞으로 기울면 필터 각도 +, 보드 명령 + = 바퀴 뒤로(앞으로 굴리려면 음수).
#include <unity.h>

#include <cmath>

#include "bala_motor.h"
#include "control_step.h"

namespace {

constexpr int kMaxCalls = 64;

struct FakeHw {
  ImuSample imu;
  bool locked;
  bool writeOk;
  bool encOk;
  int32_t encL;
  int32_t encR;
  // 기록
  int calls;
  int32_t lastCmdL;
  int32_t lastCmdR;
  bool readEncLog[kMaxCalls];
};

ImuSample fakeReadImu(void* ctx) {
  FakeHw* hw = static_cast<FakeHw*>(ctx);
  return hw->imu;
}

MotorIoResult fakeMotorIo(void* ctx, int32_t cmdL, int32_t cmdR, bool readEncoders) {
  FakeHw* hw = static_cast<FakeHw*>(ctx);
  if (hw->calls < kMaxCalls) hw->readEncLog[hw->calls] = readEncoders;
  ++hw->calls;
  hw->lastCmdL = cmdL;
  hw->lastCmdR = cmdR;
  MotorIoResult r = {};
  r.locked = hw->locked;
  if (!hw->locked) return r;
  r.writeOk = hw->writeOk;
  r.sentL = bala::clampMotor(cmdL, bala::kMotorLimit);
  r.sentR = bala::clampMotor(cmdR, bala::kMotorLimit);
  r.encRead = readEncoders && hw->encOk;
  r.encL = hw->encL;
  r.encR = hw->encR;
  return r;
}

// 앞으로 deg만큼 기운 정지 샘플(tiltFromAccel: 앞으로 기울면 ay 음수).
ImuSample tiltedSample(float deg) {
  const float rad = deg * 3.14159265f / 180.0f;
  ImuSample s = {};
  s.ax = 0.0f;
  s.ay = -sinf(rad);
  s.az = cosf(rad);
  s.gx = 0.0f;
  s.ok = true;
  return s;
}

void fakeInit(FakeHw& hw, float tiltDeg) {
  hw = FakeHw{};
  hw.imu = tiltedSample(tiltDeg);
  hw.locked = true;
  hw.writeOk = true;
  hw.encOk = true;
}

ControlHw makeHw(FakeHw& fake) {
  ControlHw hw = {};
  hw.ctx = &fake;
  hw.readImu = fakeReadImu;
  hw.motorIo = fakeMotorIo;
  return hw;
}

// 현재 NVS 계수(kp=50, ki=1, kd=2, target_deg=2, vkp=5, vki=6).
PidParams nvsPid() {
  PidParams p = pidParamsDefault();
  p.kp = 50.0f;
  p.ki = 1.0f;
  p.kd = 2.0f;
  p.targetDeg = 2.0f;
  p.vkp = 5.0f;
  p.vki = 6.0f;
  return p;
}

ControlInput makeInput(uint32_t tick, bool requested) {
  ControlInput in = {};
  in.nowUs = 1000000u + tick * kControlPeriodMs * 1000u;
  in.nowMs = in.nowUs / 1000u;
  in.gyroOffset = GyroOffset{0.0f, 0.0f, 0.0f};
  in.pid = nvsPid();
  in.mode = Mode::Normal;
  in.motorRequested = requested;
  in.estopCount = 0;
  in.estopClearCount = 0;
  in.drive = ControlDriveRx{0.0f, 0.0f, 0u, 0u};
  return in;
}

// 첫 틱은 요청 없이(무장), 이후 요청을 켜서 게이트가 허용된 상태로 n틱 진행한다.
uint32_t runArmedTicks(ControlState& st, const ControlHw& hw, ControlOutput& out, uint32_t n) {
  uint32_t tick = 0;
  controlStep(st, makeInput(tick++, false), hw, out);
  for (uint32_t i = 0; i < n; ++i) {
    controlStep(st, makeInput(tick++, true), hw, out);
  }
  return tick;
}

void test_first_valid_imu_starts_filter_without_pid() {
  FakeHw fake;
  fakeInit(fake, 0.0f);
  fake.imu.ay = -0.0872f;
  fake.imu.az = 0.9962f;
  const ControlHw hw = makeHw(fake);
  ControlState st;
  controlStateInit(st, 0, 0, 0);
  ControlOutput out = {};

  controlStep(st, makeInput(0, false), hw, out);

  TEST_ASSERT_FLOAT_WITHIN(0.01f, 5.0f, out.filterDeg);
  TEST_ASSERT_FALSE(out.hasRate);
  TEST_ASSERT_EQUAL_INT(1, fake.calls);
  TEST_ASSERT_EQUAL_INT32(0, fake.lastCmdL);
  TEST_ASSERT_EQUAL_INT32(0, fake.lastCmdR);
}

void test_gate_blocked_writes_zero_and_resets() {
  FakeHw fake;
  fakeInit(fake, 5.0f);
  const ControlHw hw = makeHw(fake);
  ControlState st;
  controlStateInit(st, 0, 0, 0);
  ControlOutput out = {};

  for (uint32_t tick = 0; tick < 10; ++tick) {
    controlStep(st, makeInput(tick, false), hw, out);
    TEST_ASSERT_EQUAL_INT32(0, fake.lastCmdL);
    TEST_ASSERT_EQUAL_INT32(0, fake.lastCmdR);
    TEST_ASSERT_FALSE(out.safety.allow);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, out.tiltOffsetDeg);
    TEST_ASSERT_EQUAL_INT(0, out.motorL);
  }
  TEST_ASSERT_EQUAL_INT(10, fake.calls);
}

void test_allowed_forward_tilt_gives_negative_board_cmd() {
  FakeHw fake;
  fakeInit(fake, 5.0f);
  const ControlHw hw = makeHw(fake);
  ControlState st;
  controlStateInit(st, 0, 0, 0);
  ControlOutput out = {};

  controlStep(st, makeInput(0, false), hw, out);
  for (uint32_t tick = 1; tick < 6; ++tick) {
    controlStep(st, makeInput(tick, true), hw, out);
    if (tick >= 2) {
      TEST_ASSERT_TRUE(out.safety.allow);
      TEST_ASSERT_TRUE(fake.lastCmdL < 0);
      TEST_ASSERT_EQUAL_INT32(fake.lastCmdL, fake.lastCmdR);
      TEST_ASSERT_TRUE(out.motorOk);
      TEST_ASSERT_EQUAL_INT(fake.lastCmdL, out.motorL);
    }
  }
}

void test_encoders_read_every_fourth_tick() {
  FakeHw fake;
  fakeInit(fake, 0.0f);
  const ControlHw hw = makeHw(fake);
  ControlState st;
  controlStateInit(st, 0, 0, 0);
  ControlOutput out = {};

  for (uint32_t tick = 0; tick < 12; ++tick) {
    controlStep(st, makeInput(tick, false), hw, out);
  }
  TEST_ASSERT_EQUAL_INT(12, fake.calls);
  for (int i = 0; i < 12; ++i) {
    // 틱 1, 5, 9(1부터 센 번호) = 인덱스 0, 4, 8
    const bool expected = (i % 4) == 0;
    TEST_ASSERT_EQUAL_MESSAGE(expected, fake.readEncLog[i], "엔코더 읽기 차례");
  }
}

void test_lock_failure_keeps_previous_motor_values() {
  FakeHw fake;
  fakeInit(fake, 5.0f);
  const ControlHw hw = makeHw(fake);
  ControlState st;
  controlStateInit(st, 0, 0, 0);
  ControlOutput out = {};

  uint32_t tick = runArmedTicks(st, hw, out, 3);
  TEST_ASSERT_TRUE(out.safety.allow);
  TEST_ASSERT_TRUE(out.motorOk);
  const int16_t prevL = out.motorL;
  const int16_t prevR = out.motorR;
  TEST_ASSERT_TRUE(prevL < 0);

  // 기울기를 바꿔 이번 틱의 명령이 달라지게 한 뒤 잠금 실패.
  fake.imu = tiltedSample(8.0f);
  fake.locked = false;
  controlStep(st, makeInput(tick++, true), hw, out);
  TEST_ASSERT_FALSE(out.motorOk);
  TEST_ASSERT_EQUAL_INT(prevL, out.motorL);
  TEST_ASSERT_EQUAL_INT(prevR, out.motorR);

  // 다시 잠기면 쓰기가 성공하고 표시가 새 값으로 바뀐다.
  fake.locked = true;
  controlStep(st, makeInput(tick++, true), hw, out);
  TEST_ASSERT_TRUE(out.motorOk);
  TEST_ASSERT_EQUAL_INT(fake.lastCmdL, out.motorL);
}

void test_write_failure_zeroes_display() {
  FakeHw fake;
  fakeInit(fake, 5.0f);
  const ControlHw hw = makeHw(fake);
  ControlState st;
  controlStateInit(st, 0, 0, 0);
  ControlOutput out = {};

  uint32_t tick = runArmedTicks(st, hw, out, 3);
  TEST_ASSERT_TRUE(out.motorL < 0);

  fake.writeOk = false;
  controlStep(st, makeInput(tick++, true), hw, out);
  TEST_ASSERT_FALSE(out.motorOk);
  TEST_ASSERT_EQUAL_INT(0, out.motorL);
  TEST_ASSERT_EQUAL_INT(0, out.motorR);
  TEST_ASSERT_TRUE(fake.lastCmdL < 0);  // 명령 자체는 보냈다
}

void test_drive_rx_count_change_feeds_drive_state() {
  FakeHw fake;
  fakeInit(fake, 0.0f);
  const ControlHw hw = makeHw(fake);
  ControlState st;
  controlStateInit(st, 0, 0, 0);
  ControlOutput out = {};

  uint32_t tick = runArmedTicks(st, hw, out, 2);
  TEST_ASSERT_TRUE(out.safety.allow);
  TEST_ASSERT_EQUAL_INT((int)DriveReason::Rearm, (int)out.drive.reason);  // 부팅 직후 중립 대기

  ControlInput in = makeInput(tick++, true);
  in.drive = ControlDriveRx{0.0f, 0.0f, in.nowMs, 1u};
  controlStep(st, in, hw, out);
  TEST_ASSERT_TRUE(out.safety.allow);
  TEST_ASSERT_NOT_EQUAL((int)DriveReason::Rearm, (int)out.drive.reason);
  TEST_ASSERT_EQUAL_INT((int)DriveReason::Active, (int)out.drive.reason);
  TEST_ASSERT_EQUAL_FLOAT(0.0f, out.drive.speedRps);
}

void test_motor_cmd_clamped_to_limit() {
  FakeHw fake;
  fakeInit(fake, 30.0f);
  const ControlHw hw = makeHw(fake);
  ControlState st;
  controlStateInit(st, 0, 0, 0);
  ControlOutput out = {};

  uint32_t tick = 0;
  controlStep(st, makeInput(tick++, false), hw, out);
  for (int i = 0; i < 4; ++i) {
    controlStep(st, makeInput(tick++, true), hw, out);
    TEST_ASSERT_TRUE(out.safety.allow);
    TEST_ASSERT_TRUE(std::abs(fake.lastCmdL) <= bala::kMotorLimit);
    TEST_ASSERT_EQUAL_INT32(fake.lastCmdL, fake.lastCmdR);
  }
  TEST_ASSERT_EQUAL_INT32(-bala::kMotorLimit, fake.lastCmdL);  // 크게 앞으로 기울면 상한까지
}

}  // namespace

void setUp() {}
void tearDown() {}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_first_valid_imu_starts_filter_without_pid);
  RUN_TEST(test_gate_blocked_writes_zero_and_resets);
  RUN_TEST(test_allowed_forward_tilt_gives_negative_board_cmd);
  RUN_TEST(test_encoders_read_every_fourth_tick);
  RUN_TEST(test_lock_failure_keeps_previous_motor_values);
  RUN_TEST(test_write_failure_zeroes_display);
  RUN_TEST(test_drive_rx_count_change_feeds_drive_state);
  RUN_TEST(test_motor_cmd_clamped_to_limit);
  return UNITY_END();
}
