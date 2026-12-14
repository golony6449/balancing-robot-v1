// PC 시뮬레이터용 C 인터페이스(SCRUM-454).
// 펌웨어의 순수 제어 루프(controlStep)를 ctypes로 부를 수 있게 감싼다.
// 시뮬에서는 한 틱 안에 물리가 진행하지 않으므로, 틱 시작에 IMU·엔코더 값을 넣어 두고
// controlStep 콜백이 그 값을 돌려주며, 모터 명령(±bala::kMotorLimit)을 되받는다.

#include <stdint.h>

#include "bala_motor.h"
#include "control_step.h"
#include "pid_params.h"

#ifdef _WIN32
#define BALA_SIM_API __declspec(dllexport)
#else
#define BALA_SIM_API __attribute__((visibility("default")))
#endif

namespace {

struct SimContext {
  ControlState state;
  PidParams pid;
  bool motor_requested;
  ControlDriveRx drive;
  ImuSample next_imu;
  int32_t next_enc_l;
  int32_t next_enc_r;
};

ImuSample simReadImu(void* rawCtx) {
  return static_cast<const SimContext*>(rawCtx)->next_imu;
}

MotorIoResult simMotorIo(void* rawCtx, int32_t cmdL, int32_t cmdR, bool readEncoders) {
  const auto* ctx = static_cast<const SimContext*>(rawCtx);
  MotorIoResult res{};
  res.locked = true;
  res.writeOk = true;
  res.sentL = bala::clampMotor(cmdL, bala::kMotorLimit);
  res.sentR = bala::clampMotor(cmdR, bala::kMotorLimit);
  // 엔코더 읽기 시도는 모터 쓰기 성공 여부와 무관하게 readEncoders가 true면 항상 성공으로 둔다.
  res.encRead = readEncoders;
  if (readEncoders) {
    res.encL = ctx->next_enc_l;
    res.encR = ctx->next_enc_r;
  }
  return res;
}

}  // namespace

extern "C" {

typedef struct {
  uint32_t now_us;
  float ax, ay, az, gx;
  int imu_ok;
  int32_t enc_l, enc_r;
} BalaTickIn;

typedef struct {
  int16_t motor_l, motor_r;
  float tilt, gyro, filt, rate;
  int allow;
  int safety_reason;
  float wheel_raw_cps, wheel_cps, tilt_offset, drv_v, drv_w;
  int drv_reason;
  int32_t enc_l, enc_r;
} BalaTickOut;

BALA_SIM_API void* bala_ctrl_create(void) {
  auto* ctx = new SimContext{};
  ctx->pid = pidParamsDefault();
  ctx->motor_requested = false;
  ctx->drive = {0.0f, 0.0f, 0u, 0u};
  ctx->next_imu = {};
  ctx->next_enc_l = 0;
  ctx->next_enc_r = 0;
  controlStateInit(ctx->state, 0u, 0u, 0u);
  return ctx;
}

BALA_SIM_API void bala_ctrl_destroy(void* h) {
  delete static_cast<SimContext*>(h);
}

BALA_SIM_API void bala_ctrl_reset(void* h) {
  if (h == nullptr) return;
  auto* ctx = static_cast<SimContext*>(h);
  ctx->motor_requested = false;
  ctx->drive = {0.0f, 0.0f, 0u, 0u};
  ctx->next_imu = {};
  ctx->next_enc_l = 0;
  ctx->next_enc_r = 0;
  controlStateInit(ctx->state, 0u, 0u, 0u);
}

BALA_SIM_API void bala_ctrl_set_pid(void* h, float kp, float ki, float kd, float target_deg,
                                    float vkp, float vki) {
  if (h == nullptr) return;
  auto* ctx = static_cast<SimContext*>(h);
  ctx->pid.kp = kp;
  ctx->pid.ki = ki;
  ctx->pid.kd = kd;
  ctx->pid.targetDeg = target_deg;
  ctx->pid.vkp = vkp;
  ctx->pid.vki = vki;
  ++ctx->pid.revision;
}

BALA_SIM_API void bala_ctrl_set_request(void* h, int requested) {
  if (h == nullptr) return;
  static_cast<SimContext*>(h)->motor_requested = (requested != 0);
}

BALA_SIM_API void bala_ctrl_send_drive(void* h, float v_rps, float w_dps, uint32_t rx_ms) {
  if (h == nullptr) return;
  auto* ctx = static_cast<SimContext*>(h);
  ctx->drive.speedRps = v_rps;
  ctx->drive.turnDps = w_dps;
  ctx->drive.rxMs = rx_ms;
  ++ctx->drive.rxCount;
}

BALA_SIM_API void bala_ctrl_tick(void* h, const BalaTickIn* in, BalaTickOut* out) {
  if (h == nullptr || in == nullptr || out == nullptr) return;
  auto* ctx = static_cast<SimContext*>(h);
  const uint32_t now_ms = in->now_us / 1000u;

  ctx->next_imu = {in->ax, in->ay, in->az, in->gx, 0.0f, 0.0f, now_ms, in->imu_ok != 0};
  ctx->next_enc_l = in->enc_l;
  ctx->next_enc_r = in->enc_r;

  ControlInput cin{};
  cin.nowUs = in->now_us;
  cin.nowMs = now_ms;
  cin.gyroOffset = {0.0f, 0.0f, 0.0f};
  cin.pid = ctx->pid;
  cin.mode = Mode::Normal;
  cin.motorRequested = ctx->motor_requested;
  cin.estopCount = 0u;
  cin.estopClearCount = 0u;
  cin.drive = ctx->drive;

  const ControlHw hw{ctx, simReadImu, simMotorIo};
  ControlOutput cout{};
  controlStep(ctx->state, cin, hw, cout);

  out->motor_l = cout.motorL;
  out->motor_r = cout.motorR;
  out->tilt = cout.tiltDeg;
  out->gyro = cout.gyroDeg;
  out->filt = cout.filterDeg;
  out->rate = cout.rateDegPerSec;
  out->allow = cout.safety.allow ? 1 : 0;
  out->safety_reason = static_cast<int>(cout.safety.reason);
  out->wheel_raw_cps = cout.wheelSpeedRawCps;
  out->wheel_cps = cout.wheelSpeedCps;
  out->tilt_offset = cout.tiltOffsetDeg;
  out->drv_v = cout.drive.speedRps;
  out->drv_w = cout.drive.turnDps;
  out->drv_reason = static_cast<int>(cout.drive.reason);
  out->enc_l = cout.encL;
  out->enc_r = cout.encR;
}

}  // extern "C"
