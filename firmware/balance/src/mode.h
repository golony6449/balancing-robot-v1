#pragma once

// 하드웨어에 기대지 않는 순수 모드 판정.
enum class Mode { Normal, Wired, Charging };

// USB 전원 연결 상태(SCRUM-372).
// Unknown은 I2C 읽기 오류 등 상태를 확정할 수 없는 경우로, 안전을 위해 연결된 것으로 취급한다.
enum class UsbPowerState { Disconnected, Charging, Full, Unknown };

// Disconnected만 명확히 USB 분리로 보고, Charging·Full·Unknown은 안전하게 차단한다(fail-safe).
inline bool isUsbPowerConnected(UsbPowerState s) {
  switch (s) {
    case UsbPowerState::Disconnected: return false;
    case UsbPowerState::Charging:
    case UsbPowerState::Full:
    case UsbPowerState::Unknown:
    default: return true;
  }
}

inline const char* usbPowerStateName(UsbPowerState s) {
  switch (s) {
    case UsbPowerState::Disconnected: return "disconnected";
    case UsbPowerState::Charging: return "charging";
    case UsbPowerState::Full: return "full";
    case UsbPowerState::Unknown: return "unknown";
  }
  return "unknown";
}

// 유선 모드가 충전보다 먼저다. USB를 꽂으면 충전 중이거나 만충이라, 유선 모드에서는
// USB가 연결되어 있어도 센서 화면을 유지한다(사용자 확인).
inline Mode decideMode(bool wiredOn, UsbPowerState usb) {
  if (wiredOn) return Mode::Wired;
  if (isUsbPowerConnected(usb)) return Mode::Charging;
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
