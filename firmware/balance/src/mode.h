#pragma once

// 하드웨어에 기대지 않는 순수 모드 판정.
enum class Mode { Normal, Wired, Charging };

// 작업 2(SCRUM-370)에서 유선 모드 규칙을 확정한다. 작업 1에서는 wiredOn=false로만 부른다.
inline Mode decideMode(bool wiredOn, bool charging) {
  (void)wiredOn;
  return charging ? Mode::Charging : Mode::Normal;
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
