#include "ui.h"

#include <M5Unified.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

namespace {

M5Canvas canvas(&M5.Display);  // 화면 밖에서 그린 뒤 한 번에 옮겨 깜빡임을 없앤다
bool screenOn = true;
bool canvasReady = false;

// 맨 아래 버튼 안내(SCRUM-362). 크기 2(글자 12px)에서 x=10부터 25자(310px)가 화면 폭 320px 안에 든다.
// C는 1초 길게 눌러야 네트워크 토글(C 짧게는 비상 정지 해제).
constexpr const char* kButtonGuide = "A:scr/hold B:wire C:net1s";

// 기본 폰트(ASCII) 기준으로 글자를 가운데 정렬할 x를 구한다.
// 기본 폰트는 글자 폭 6px, 높이 8px에 텍스트 크기를 곱한 크기로 그려진다.
int centeredX(const char* text, int textSize) {
  const int w = (int)strlen(text) * 6 * textSize;
  return (canvas.width() - w) / 2;
}

// 번개 아이콘은 충전 중이거나 만충(USB 연결 확인)일 때만 표시한다(Unknown 제외).
bool hasUsbPowerBolt(UsbPowerState s) {
  return s == UsbPowerState::Charging || s == UsbPowerState::Full;
}

const char* usbPowerScreenText(UsbPowerState s) {
  switch (s) {
    case UsbPowerState::Charging: return "CHARGING";
    case UsbPowerState::Full: return "CHARGED (USB)";
    case UsbPowerState::Unknown: return "USB UNKNOWN";
    case UsbPowerState::Disconnected: return "NOT CHARGING";
  }
  return "USB UNKNOWN";
}

// 상단 오른쪽의 작은 4칸 배터리 아이콘. USB 전원이 확인되면 번개를 함께 그린다.
void drawSmallBattery(int x, int y, int level, bool showBolt) {
  constexpr int kW = 40, kH = 18, kBorder = 2, kGap = 2, kCells = 4;
  constexpr int kNubW = 4, kNubH = 8;
  auto& d = canvas;

  const int filled = level <= 0 ? 0 : (level + 24) / 25;  // 0~4칸
  const uint16_t color = filled >= 3 ? TFT_GREEN : filled == 2 ? TFT_YELLOW : TFT_RED;

  for (int i = 0; i < kBorder; ++i) {
    d.drawRect(x + i, y + i, kW - 2 * i, kH - 2 * i, TFT_WHITE);
  }
  d.fillRect(x + kW, y + (kH - kNubH) / 2, kNubW, kNubH, TFT_WHITE);

  const int innerX = x + kBorder + kGap;
  const int innerY = y + kBorder + kGap;
  const int innerW = kW - 2 * (kBorder + kGap);
  const int innerH = kH - 2 * (kBorder + kGap);
  const int cellW = (innerW - (kCells - 1) * kGap) / kCells;
  for (int i = 0; i < kCells; ++i) {
    const int cx = innerX + i * (cellW + kGap);
    if (i < filled) {
      d.fillRect(cx, innerY, cellW, innerH, color);
    } else {
      d.drawRect(cx, innerY, cellW, innerH, TFT_DARKGREY);
    }
  }

  if (showBolt) {  // 번개 표시
    const int bx = x + kW + kNubW + 4;
    const int by = y - 2;
    d.fillTriangle(bx + 5, by, bx, by + 10, bx + 5, by + 10, TFT_YELLOW);
    d.fillTriangle(bx + 3, by + 7, bx + 9, by + 7, bx + 1, by + 18, TFT_YELLOW);
  }
}

// 충전 화면의 큰 4칸 배터리 아이콘(charge-only 펌웨어와 같은 구성).
void drawBigBattery(int x, int y, int level, bool showBolt) {
  constexpr int kW = 140, kH = 56, kBorder = 4, kGap = 4, kCells = 4;
  constexpr int kNubW = 10, kNubH = 24;
  auto& d = canvas;

  const int filled = level <= 0 ? 0 : (level + 24) / 25;  // 0~4칸
  const uint16_t color = filled >= 3 ? TFT_GREEN : filled == 2 ? TFT_YELLOW : TFT_RED;

  for (int i = 0; i < kBorder; ++i) {
    d.drawRect(x + i, y + i, kW - 2 * i, kH - 2 * i, TFT_WHITE);
  }
  d.fillRect(x + kW, y + (kH - kNubH) / 2, kNubW, kNubH, TFT_WHITE);

  const int innerX = x + kBorder + kGap;
  const int innerY = y + kBorder + kGap;
  const int innerW = kW - 2 * (kBorder + kGap);
  const int innerH = kH - 2 * (kBorder + kGap);
  const int cellW = (innerW - (kCells - 1) * kGap) / kCells;
  for (int i = 0; i < kCells; ++i) {
    const int cx = innerX + i * (cellW + kGap);
    if (i < filled) {
      d.fillRect(cx, innerY, cellW, innerH, color);
    } else {
      d.drawRect(cx, innerY, cellW, innerH, TFT_DARKGREY);
    }
  }

  if (showBolt) {  // 번개 표시
    const int bx = x + kW + kNubW + 16;
    const int by = y + 4;
    d.fillTriangle(bx + 14, by, bx, by + 28, bx + 14, by + 28, TFT_YELLOW);
    d.fillTriangle(bx + 10, by + 20, bx + 24, by + 20, bx + 6, by + 48, TFT_YELLOW);
  }
}

// 네트워크 상태 1줄(텍스트 크기 2, x=10). 센서 화면과 충전 화면이 함께 쓴다.
void drawNetLine(const UiState& s, int y) {
  auto& d = canvas;
  d.setTextSize(2);
  d.setCursor(10, y);
  if (!s.netEnabled || s.netState == NetState::Disabled) {
    d.setTextColor(TFT_DARKGREY, TFT_BLACK);
    d.print("NET OFF");
  } else if (s.netState == NetState::Connected) {
    d.setTextColor(TFT_GREEN, TFT_BLACK);
    d.printf("NET ON %ddBm #%lu", s.netRssi, (unsigned long)s.netTxPackets);
  } else if (s.netState == NetState::Connecting) {
    d.setTextColor(TFT_YELLOW, TFT_BLACK);
    d.print("NET CONN...");
  } else {
    d.setTextColor(TFT_ORANGE, TFT_BLACK);
    d.print("NET RETRY");
  }
}

// 모터 안전 배지(SCRUM-362): "TILT" 글자 오른쪽(y=44~68)의 빈 자리. 하나만 보인다.
// 제어 루프 멈춤 > 비상 정지 > 기울기 > 센서 > 손 떼기 대기. 모드 차단은 맨 위 모드 표시로 충분하다.
void drawSafetyBadge(const UiState& s) {
  auto& d = canvas;
  const char* text = nullptr;
  uint16_t bg = TFT_RED;
  if (s.controlStalled) {
    text = "CTRL STALL";
  } else {
    switch (s.safetyReason) {
      case SafetyReason::EStop: text = "E-STOP  C:release"; break;
      case SafetyReason::Tilt: text = "TILT LOCK"; break;
      case SafetyReason::Sensor: text = "SENSOR LOCK"; break;
      case SafetyReason::Rearm:
        text = "RELEASE A";
        bg = TFT_ORANGE;
        break;
      case SafetyReason::None:
      case SafetyReason::Mode: break;
    }
  }
  if (text == nullptr) return;
  d.setTextSize(2);
  const int w = (int)strlen(text) * 12 + 8;  // 글자 폭 12px(크기 2) + 좌우 여백
  d.fillRect(96, 44, w, 24, bg);
  d.setTextColor(TFT_WHITE, bg);
  d.setCursor(100, 48);
  d.print(text);
}

// 센서 화면: 모드·배터리, 기울기, 가속도·자이로.
void drawSensorScreen(const UiState& s) {
  auto& d = canvas;
  d.fillScreen(TFT_BLACK);

  // 맨 위 줄: 이름, 모드 표시, 작은 배터리 아이콘
  d.setTextSize(2);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.setCursor(10, 8);
  d.print("Bala2");
  if (s.mode == Mode::Wired) {
    d.fillRect(80, 2, 84, 24, TFT_ORANGE);  // 유선 모드 배지
    d.setTextColor(TFT_WHITE, TFT_ORANGE);
    d.setCursor(88, 6);
    d.print("WIRED");
  } else {
    d.setTextColor(TFT_DARKGREY, TFT_BLACK);
    d.setCursor(88, 6);
    d.print(modeName(s.mode));
  }
  drawSmallBattery(258, 6, s.batteryLevel, hasUsbPowerBolt(s.usbPower));

  // 자이로 보정 결과 표시: 모드 배지와 배터리 아이콘 사이의 빈 자리(한글 폰트 efontKR)
  d.setFont(&fonts::efontKR_12);
  d.setTextSize(1);
  d.setCursor(176, 8);
  switch (s.cal) {
    case CalSource::Measured:
      d.setTextColor(TFT_GREEN, TFT_BLACK);
      d.print("보정됨");
      break;
    case CalSource::Stored:
      d.setTextColor(TFT_YELLOW, TFT_BLACK);
      d.print("이전 보정");
      break;
    case CalSource::None:
      d.setTextColor(TFT_RED, TFT_BLACK);
      d.print("보정 안 됨");
      break;
  }
  d.setFont(&fonts::Font0);  // 나머지는 기본 폰트

  // 가운데: 기울기
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.setTextSize(2);
  d.setCursor(10, 48);
  d.print("TILT");
  drawSafetyBadge(s);
  d.setTextSize(4);
  d.setCursor(10, 72);
  if (isnan(s.tiltDeg)) {
    d.setTextColor(TFT_DARKGREY, TFT_BLACK);
    d.print("--");
  } else {
    d.setTextColor(TFT_CYAN, TFT_BLACK);
    d.printf("%.1f deg", s.tiltDeg);
  }

  // 가속도·자이로
  d.setTextSize(2);
  d.setCursor(10, 128);
  if (s.motorL != 0 || s.motorR != 0) {
    // 모터 방향 시험 중(SCRUM-361): ACC 자리에 보낸 명령과 엔코더를 보여 준다.
    d.setTextColor(TFT_YELLOW, TFT_BLACK);
    d.printf("MOT %d E %ld %ld", (int)s.motorL, (long)s.encL, (long)s.encR);
  } else if (!s.imu.ok) {
    d.setTextColor(TFT_RED, TFT_BLACK);
    d.print("ACC imu fail");
  } else {
    d.setTextColor(TFT_WHITE, TFT_BLACK);
    d.printf("ACC %.2f %.2f %.2f", s.imu.ax, s.imu.ay, s.imu.az);
  }
  d.setCursor(10, 160);
  if (!s.imu.ok) {
    d.setTextColor(TFT_RED, TFT_BLACK);
    d.print("GYR imu fail");
  } else {
    d.setTextColor(TFT_WHITE, TFT_BLACK);
    d.printf("GYR %.1f %.1f %.1f", s.imu.gx, s.imu.gy, s.imu.gz);
  }

  // 네트워크 상태 1줄(y=186: GYR y=160~176과 안내 y=210 사이)
  drawNetLine(s, 186);

  // 맨 아래 안내
  d.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  d.setCursor(10, 210);
  d.print(kButtonGuide);
}

// 충전 화면: charge-only 펌웨어와 같은 구성.
void drawChargingScreen(const UiState& s) {
  auto& d = canvas;
  d.fillScreen(TFT_BLACK);

  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.setTextSize(2);
  d.setCursor(10, 10);
  d.print("Bala2 charge mode");

  drawBigBattery(10, 45, s.batteryLevel, hasUsbPowerBolt(s.usbPower));

  d.setCursor(10, 115);
  d.print(usbPowerScreenText(s.usbPower));

  d.setCursor(10, 150);
  d.setTextColor(s.motorOk ? TFT_GREEN : TFT_RED, TFT_BLACK);
  d.print(s.motorOk ? "motor: stopped" : "motor: I2C FAIL");

  // 네트워크 상태 1줄(y=182: motor 줄 y=150~166과 안내 y=215 사이)
  drawNetLine(s, 182);

  d.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  d.setCursor(10, 215);
  d.print(kButtonGuide);
}

}  // namespace

void uiBegin() {
  canvas.setColorDepth(8);
  canvasReady = canvas.createSprite(M5.Display.width(), M5.Display.height()) != nullptr;
  if (!canvasReady) Serial.println("canvas alloc failed");
}

void uiSetScreenOn(bool on) {
  screenOn = on;
  if (on) {
    M5.Display.wakeup();
    M5.Display.setBrightness(40);
  } else {
    M5.Display.sleep();
  }
}

void uiDraw(const UiState& s) {
  if (!screenOn || !canvasReady) return;
  if (s.mode == Mode::Charging) {
    drawChargingScreen(s);
  } else {
    drawSensorScreen(s);
  }
  canvas.pushSprite(0, 0);
}

void uiDrawCalibration(int secondsLeft) {
  if (!canvasReady) return;  // 화면 꺼짐(screenOn)과 상관없이 그린다

  auto& d = canvas;
  d.fillScreen(TFT_BLACK);

  // 한글 문구는 efontKR(M5GFX 내장 한글 폰트)로, 숫자는 기본 폰트로 그린다
  const char* kTitle = "가만히 두세요";
  d.setFont(&fonts::efontKR_24);
  d.setTextSize(1);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.setCursor((d.width() - d.textWidth(kTitle)) / 2, 24);
  d.print(kTitle);
  d.setFont(&fonts::Font0);

  char secondsText[8];
  snprintf(secondsText, sizeof(secondsText), "%d", secondsLeft);
  d.setTextColor(TFT_CYAN, TFT_BLACK);
  d.setTextSize(8);
  d.setCursor(centeredX(secondsText, 8), 80);
  d.print(secondsText);

  const char* kSub = "자이로 보정 중";
  d.setFont(&fonts::efontKR_16);
  d.setTextSize(1);
  d.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  d.setCursor((d.width() - d.textWidth(kSub)) / 2, 180);
  d.print(kSub);
  d.setFont(&fonts::Font0);

  canvas.pushSprite(0, 0);
}
