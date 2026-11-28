#pragma once

// 하드웨어에 기대지 않는 순수 모드 판정.
enum class Mode { Normal, Wired, Charging };

// 유선 모드가 충전보다 먼저다. USB를 꽂으면 거의 항상 충전 중이라, 유선 모드에서는
// 충전 중이어도 센서 화면을 유지한다(사용자 확인).
inline Mode decideMode(bool wiredOn, bool charging) {
  if (wiredOn) return Mode::Wired;
  if (charging) return Mode::Charging;
  return Mode::Normal;
}

// Normal일 때만 모터를 움직일 수 있다(이 회차에서는 모터를 움직이지 않는다).
inline bool motorsAllowed(Mode m) { return m == Mode::Normal; }

inline const char* modeName(Mode m) {
  switch (m) {
    case Mode::Normal: return "NORMAL";
    case Mode::Wired: return "WIRED";
    case Mode::Charging: return "CHARGING";
  }
  return "NORMAL";
}
