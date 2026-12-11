#include "pid_params.h"

#include <cmath>

namespace {

bool isInRange(float value, float minVal, float maxVal) {
  return std::isfinite(value) && value >= minVal && value <= maxVal;
}

float normalizeZero(float value) { return (value == 0.0f) ? 0.0f : value; }

}  // namespace

const char* pidErrorName(PidError err) {
  switch (err) {
    case PidError::None: return "-";
    case PidError::InvalidParam: return "invalid_param";
    case PidError::OutOfRange: return "out_of_range";
    case PidError::MotorsRunning: return "motors_running";
    case PidError::NvsError: return "nvs_error";
    case PidError::UnknownOp: return "unknown_op";
  }
  return "invalid_param";
}

PidParams pidParamsDefault() { return {0.0f, 0.0f, 0.0f, 0.0f, 0, false, 0.0f, 0.0f}; }

bool pidParamsValuesValid(const PidParams& p) {
  return isInRange(p.kp, kPidKpMin, kPidKpMax) && isInRange(p.ki, kPidKiMin, kPidKiMax) &&
         isInRange(p.kd, kPidKdMin, kPidKdMax) &&
         isInRange(p.targetDeg, kPidTargetDegMin, kPidTargetDegMax) &&
         isInRange(p.vkp, kPidVkpMin, kPidVkpMax) && isInRange(p.vki, kPidVkiMin, kPidVkiMax);
}

PidError pidParamsApplyPatch(PidParams& current, const PidPatch& patch) {
  if (!patch.hasKp && !patch.hasKi && !patch.hasKd && !patch.hasTargetDeg && !patch.hasVkp &&
      !patch.hasVki) {
    return PidError::InvalidParam;
  }

  // 먼저 모든 선택 필드의 유한성(NaN/Inf 거부)을 검사한다.
  if ((patch.hasKp && !std::isfinite(patch.kp)) || (patch.hasKi && !std::isfinite(patch.ki)) ||
      (patch.hasKd && !std::isfinite(patch.kd)) ||
      (patch.hasTargetDeg && !std::isfinite(patch.targetDeg)) ||
      (patch.hasVkp && !std::isfinite(patch.vkp)) ||
      (patch.hasVki && !std::isfinite(patch.vki))) {
    return PidError::InvalidParam;
  }

  // 다음으로 허용 범위를 검사한다. 하나라도 벗어나면 current를 건드리지 않는다.
  if ((patch.hasKp && !isInRange(patch.kp, kPidKpMin, kPidKpMax)) ||
      (patch.hasKi && !isInRange(patch.ki, kPidKiMin, kPidKiMax)) ||
      (patch.hasKd && !isInRange(patch.kd, kPidKdMin, kPidKdMax)) ||
      (patch.hasTargetDeg && !isInRange(patch.targetDeg, kPidTargetDegMin, kPidTargetDegMax)) ||
      (patch.hasVkp && !isInRange(patch.vkp, kPidVkpMin, kPidVkpMax)) ||
      (patch.hasVki && !isInRange(patch.vki, kPidVkiMin, kPidVkiMax))) {
    return PidError::OutOfRange;
  }

  if (patch.hasKp) current.kp = normalizeZero(patch.kp);
  if (patch.hasKi) current.ki = normalizeZero(patch.ki);
  if (patch.hasKd) current.kd = normalizeZero(patch.kd);
  if (patch.hasTargetDeg) current.targetDeg = normalizeZero(patch.targetDeg);
  if (patch.hasVkp) current.vkp = normalizeZero(patch.vkp);
  if (patch.hasVki) current.vki = normalizeZero(patch.vki);

  ++current.revision;
  current.persisted = false;
  return PidError::None;
}

void pidParamsReset(PidParams& current) {
  current.kp = 0.0f;
  current.ki = 0.0f;
  current.kd = 0.0f;
  current.targetDeg = 0.0f;
  current.vkp = 0.0f;
  current.vki = 0.0f;
  ++current.revision;
  current.persisted = false;
}
