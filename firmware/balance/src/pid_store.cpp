#include "pid_store.h"

#include <Preferences.h>
#include <stdint.h>

namespace {

constexpr const char* kNamespace = "balpid";
constexpr const char* kKeyVersion = "ver";
constexpr const char* kKeyValues = "vals";
constexpr uint8_t kVersionV1 = 1;  // 4 floats(16B): kp, ki, kd, target_deg
constexpr uint8_t kVersion = 2;    // 6 floats(24B): V1 + vkp, vki

// SCRUM-363 시절(ver=1) 저장 레이아웃.
struct StoredPidValuesV1 {
  float kp;
  float ki;
  float kd;
  float targetDeg;
};

// SCRUM-367(ver=2) 저장 레이아웃. 기존 4개 뒤에 속도 루프 계수를 덧붙인다.
struct StoredPidValuesV2 {
  float kp;
  float ki;
  float kd;
  float targetDeg;
  float vkp;
  float vki;
};

// 저장값을 PidParams 후보로 옮긴다. 범위 검증은 호출 측에서 한다.
PidParams makeCandidate(float kp, float ki, float kd, float targetDeg, float vkp, float vki) {
  PidParams candidate = pidParamsDefault();
  candidate.kp = kp;
  candidate.ki = ki;
  candidate.kd = kd;
  candidate.targetDeg = targetDeg;
  candidate.vkp = vkp;
  candidate.vki = vki;
  candidate.persisted = true;
  return candidate;
}

}  // namespace

bool loadPidParams(PidParams& out) {
  Preferences prefs;
  if (!prefs.begin(kNamespace, true)) return false;

  bool ok = false;
  const uint8_t version = prefs.getUChar(kKeyVersion, 0);
  const size_t len = prefs.getBytesLength(kKeyValues);

  if (version == kVersion && len == sizeof(StoredPidValuesV2)) {
    StoredPidValuesV2 v = {};
    if (prefs.getBytes(kKeyValues, &v, sizeof(v)) == sizeof(v)) {
      const PidParams candidate = makeCandidate(v.kp, v.ki, v.kd, v.targetDeg, v.vkp, v.vki);
      if (pidParamsValuesValid(candidate)) {
        out = candidate;
        ok = true;
      }
    }
  } else if (version == kVersionV1 && len == sizeof(StoredPidValuesV1)) {
    // 구 펌웨어 저장값: 기존 4개는 무손실로 살리고 속도 루프 계수만 0으로 채운다.
    StoredPidValuesV1 v = {};
    if (prefs.getBytes(kKeyValues, &v, sizeof(v)) == sizeof(v)) {
      const PidParams candidate = makeCandidate(v.kp, v.ki, v.kd, v.targetDeg, 0.0f, 0.0f);
      if (pidParamsValuesValid(candidate)) {
        out = candidate;
        ok = true;
      }
    }
  }

  prefs.end();
  return ok;
}

bool savePidParams(const PidParams& p) {
  if (!pidParamsValuesValid(p)) return false;

  Preferences prefs;
  if (!prefs.begin(kNamespace, false)) return false;

  const StoredPidValuesV2 v = {p.kp, p.ki, p.kd, p.targetDeg, p.vkp, p.vki};
  const bool ok = prefs.putUChar(kKeyVersion, kVersion) == 1 &&
                  prefs.putBytes(kKeyValues, &v, sizeof(v)) == sizeof(v);

  prefs.end();
  return ok;
}
