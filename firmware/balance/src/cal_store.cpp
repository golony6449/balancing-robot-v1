#include "cal_store.h"

#include <Preferences.h>
#include <math.h>
#include <stddef.h>
#include <stdint.h>

namespace {

constexpr const char* kNamespace = "balgyro";  // 공장 펌웨어의 Bala2Cal과 다른 이름
constexpr const char* kKeyVersion = "ver";
constexpr const char* kKeyOffset = "off";
constexpr uint8_t kVersion = 1;

bool hasNan(const GyroOffset& o) { return isnan(o.x) || isnan(o.y) || isnan(o.z); }

}  // namespace

bool loadGyroOffset(GyroOffset& out) {
  Preferences prefs;
  if (!prefs.begin(kNamespace, true)) return false;  // 읽기 전용으로 연다

  bool ok = false;
  // 버전과 길이를 먼저 확인하고, NaN이 섞인 값은 쓰지 않는다.
  if (prefs.getUChar(kKeyVersion, 0) == kVersion &&
      prefs.getBytesLength(kKeyOffset) == sizeof(GyroOffset)) {
    GyroOffset o = {};
    if (prefs.getBytes(kKeyOffset, &o, sizeof(o)) == sizeof(o) && !hasNan(o)) {
      out = o;
      ok = true;
    }
  }

  prefs.end();
  return ok;
}

bool saveGyroOffset(const GyroOffset& o) {
  Preferences prefs;
  if (!prefs.begin(kNamespace, false)) return false;

  const bool ok = prefs.putUChar(kKeyVersion, kVersion) == 1 &&
                  prefs.putBytes(kKeyOffset, &o, sizeof(o)) == sizeof(o);

  prefs.end();
  return ok;
}
