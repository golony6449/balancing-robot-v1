// Bala2 Fire 충전 전용 펌웨어.
// USB가 꽂혀 있으면 전원을 끌 수 없으므로, 켜진 상태에서 모터를 계속 멈춰 둔다.
#include <M5Unified.h>

namespace {

constexpr uint8_t kBalaAddr = 0x3A;     // Bala2 모터 보드(STM32)
constexpr uint8_t kRegSpeed = 0x00;     // int16 big-endian x2 (왼쪽, 오른쪽)
constexpr uint8_t kRegEncoder = 0x10;   // int32 big-endian x2
constexpr uint32_t kI2cFreq = 400000;

constexpr uint32_t kStopIntervalMs = 200;
constexpr uint32_t kDrawIntervalMs = 1000;

M5Canvas canvas(&M5.Display);  // 화면 밖에서 그린 뒤 한 번에 옮겨 깜빡임을 없앤다
bool screenOn = true;
uint32_t lastStop = 0;
uint32_t lastDraw = 0;

bool stopMotors() {
  const uint8_t zero[4] = {0, 0, 0, 0};
  return M5.In_I2C.writeRegister(kBalaAddr, kRegSpeed, zero, sizeof(zero), kI2cFreq);
}

bool readEncoders(int32_t& left, int32_t& right) {
  uint8_t buf[8];
  if (!M5.In_I2C.readRegister(kBalaAddr, kRegEncoder, buf, sizeof(buf), kI2cFreq)) {
    return false;
  }
  left = (int32_t)((uint32_t)buf[0] << 24 | (uint32_t)buf[1] << 16 | (uint32_t)buf[2] << 8 | buf[3]);
  right = (int32_t)((uint32_t)buf[4] << 24 | (uint32_t)buf[5] << 16 | (uint32_t)buf[6] << 8 | buf[7]);
  return true;
}

void scanI2c() {
  bool found[120] = {};
  M5.In_I2C.scanID(found, kI2cFreq);
  Serial.print("I2C devices:");
  for (int i = 8; i < 120; ++i) {
    if (found[i]) Serial.printf(" 0x%02X", i);
  }
  Serial.println();
}

const char* chargeText() {
  switch (M5.Power.isCharging()) {
    case m5::Power_Class::is_charging: return "CHARGING";
    case m5::Power_Class::is_discharging: return "NOT CHARGING";
    default: return "UNKNOWN";
  }
}

// IP5306은 잔량을 25% 단위로만 알려 주므로 4칸 배터리 아이콘으로 그린다.
void drawBattery(int x, int y, int level, bool charging) {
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

  if (charging) {  // 번개 표시
    const int bx = x + kW + kNubW + 16;
    const int by = y + 4;
    d.fillTriangle(bx + 14, by, bx, by + 28, bx + 14, by + 28, TFT_YELLOW);
    d.fillTriangle(bx + 10, by + 20, bx + 24, by + 20, bx + 6, by + 48, TFT_YELLOW);
  }
}

void draw(bool motorOk) {
  int32_t left = 0, right = 0;
  const bool encOk = readEncoders(left, right);

  auto& d = canvas;
  d.fillScreen(TFT_BLACK);
  d.setTextColor(TFT_WHITE, TFT_BLACK);
  d.setTextSize(2);
  d.setCursor(10, 10);
  d.println("Bala2 charge mode");
  d.println();

  drawBattery(10, 45, M5.Power.getBatteryLevel(),
              M5.Power.isCharging() == m5::Power_Class::is_charging);

  d.setTextSize(2);
  d.setCursor(10, 115);
  d.println(chargeText());

  d.setCursor(10, 150);
  d.setTextColor(motorOk ? TFT_GREEN : TFT_RED, TFT_BLACK);
  d.println(motorOk ? "motor: stopped" : "motor: I2C FAIL");

  d.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
  d.setCursor(10, 180);
  if (encOk) {
    d.printf("enc L%ld R%ld\n", (long)left, (long)right);
  } else {
    d.println("enc: read fail");
  }
  d.setCursor(10, 215);
  d.println("A: screen on/off");
  canvas.pushSprite(0, 0);

  Serial.printf("bat=%d%% %s motor=%s enc=%s L=%ld R=%ld\n", M5.Power.getBatteryLevel(),
                chargeText(), motorOk ? "ok" : "fail", encOk ? "ok" : "fail", (long)left,
                (long)right);
}

}  // namespace

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  stopMotors();  // 가장 먼저 멈춘다

  Serial.begin(115200);
  M5.Display.setBrightness(40);
  canvas.setColorDepth(8);
  if (!canvas.createSprite(M5.Display.width(), M5.Display.height())) Serial.println("canvas alloc failed");
  scanI2c();
  draw(stopMotors());
}

void loop() {
  M5.update();
  const uint32_t now = millis();

  static bool motorOk = true;
  if (now - lastStop >= kStopIntervalMs) {
    lastStop = now;
    motorOk = stopMotors();
  }

  if (M5.BtnA.wasPressed()) {
    screenOn = !screenOn;
    if (screenOn) {
      M5.Display.wakeup();
      M5.Display.setBrightness(40);
      lastDraw = 0;
    } else {
      M5.Display.sleep();
    }
  }

  if (screenOn && now - lastDraw >= kDrawIntervalMs) {
    lastDraw = now;
    draw(motorOk);
  }
  delay(10);
}
