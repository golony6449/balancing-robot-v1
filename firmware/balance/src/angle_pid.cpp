#include "angle_pid.h"

#include <cmath>
#include <stdint.h>

#include "bala_motor.h"

void anglePidReset(AnglePidState& state) {
  state.integral = 0.0f;
}

AnglePidOutput anglePidStep(AnglePidState& state, const PidParams& params, float angleDeg,
                            float rateDegPerSec, float dtSec, int16_t outputLimit) {
  const AnglePidOutput zero = {0.0f, 0.0f, 0.0f, 0.0f, 0};

  if (!std::isfinite(angleDeg) || !std::isfinite(rateDegPerSec) || !std::isfinite(dtSec) ||
      !std::isfinite(params.kp) || !std::isfinite(params.ki) || !std::isfinite(params.kd) ||
      !std::isfinite(params.targetDeg)) {
    return zero;
  }
  if (dtSec <= 0.0f || outputLimit <= 0) {
    return zero;
  }

  const int16_t effectiveLimit = bala::clampMotor(outputLimit, bala::kMotorFullScale);
  const float limitF = static_cast<float>(effectiveLimit);
  const float dt = (dtSec > kAnglePidMaxDtSec) ? kAnglePidMaxDtSec : dtSec;

  const float error = angleDeg - params.targetDeg;
  const float p = params.kp * error;
  const float d = params.kd * rateDegPerSec;
  float i = 0.0f;

  if (params.ki <= 0.0f) {
    // 적분 끄기: 잔여 적분을 지워 다시 켰을 때 옛 값이 남지 않게 한다.
    state.integral = 0.0f;
  } else {
    const float maxIntegral = limitF / params.ki;
    if (state.integral > maxIntegral) state.integral = maxIntegral;
    if (state.integral < -maxIntegral) state.integral = -maxIntegral;

    // 안티와인드업: 출력이 이미 포화이고 오차가 포화를 더 키우는 방향이면 적분을 멈춘다.
    const float preTotal = p + params.ki * state.integral + d;
    const bool windupBlocked = (preTotal >= limitF && error > 0.0f) || (preTotal <= -limitF && error < 0.0f);
    if (!windupBlocked) {
      state.integral += error * dt;
      if (state.integral > maxIntegral) state.integral = maxIntegral;
      if (state.integral < -maxIntegral) state.integral = -maxIntegral;
    }
    i = params.ki * state.integral;
  }

  float total = p + i + d;
  if (total > limitF) total = limitF;
  if (total < -limitF) total = -limitF;

  const int32_t rounded = static_cast<int32_t>(std::lround(total));
  const int16_t forwardCmd = bala::clampMotor(rounded, effectiveLimit);
  return AnglePidOutput{p, i, d, total, forwardCmd};
}

int16_t anglePidToMotorBoardCmd(int16_t forwardCmd) {
  if (forwardCmd == INT16_MIN) return INT16_MAX;
  return static_cast<int16_t>(-forwardCmd);
}
