#include "pid_store.h"

#include <Preferences.h>
#include <stdint.h>

namespace {

constexpr const char* kNamespace = "balpid";
constexpr const char* kKeyVersion = "ver";
constexpr const char* kKeyValues = "vals";
constexpr uint8_t kVersion = 1;

// NVS에는 영속화할 계수 4개만 고정 레이아웃으로 저장한다.
struct StoredPidValues {
  float kp;
  float ki;
  float kd;
  float targetDeg;
};

}  // namespace

bool loadPidParams(PidParams& out) {
  Preferences prefs;
  if (!prefs.begin(kNamespace, true)) return false;

  bool ok = false;
  if (prefs.getUChar(kKeyVersion, 0) == kVersion &&
      prefs.getBytesLength(kKeyValues) == sizeof(StoredPidValues)) {
    StoredPidValues v = {};
    if (prefs.getBytes(kKeyValues, &v, sizeof(v)) == sizeof(v)) {
      const PidParams candidate = {v.kp, v.ki, v.kd, v.targetDeg, 0, true};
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

  const StoredPidValues v = {p.kp, p.ki, p.kd, p.targetDeg};
  const bool ok = prefs.putUChar(kKeyVersion, kVersion) == 1 &&
                  prefs.putBytes(kKeyValues, &v, sizeof(v)) == sizeof(v);

  prefs.end();
  return ok;
}
