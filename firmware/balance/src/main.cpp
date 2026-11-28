// Bala2 Fire 밸런싱 로봇 펌웨어 1단계 1회차.
// IMU를 읽어 화면과 시리얼로 보여 주고, 모터는 모드와 상관없이 항상 정지 상태로 둔다.
#include <M5Unified.h>
#include <math.h>
#include <stdio.h>

#include "bala_motor.h"
#include "imu_reader.h"
#include "mode.h"
#include "tilt.h"
#include "ui.h"

namespace {

constexpr uint32_t kImuIntervalMs = 10;
constexpr uint32_t kStopIntervalMs = 200;
constexpr uint32_t kStatusIntervalMs = 100;
constexpr uint32_t kUiIntervalMs = 200;
constexpr uint32_t kBatteryIntervalMs = 1000;

bool screenOn = true;
bool wiredOn = false;  // B 버튼 유선 모드. RAM에만 두고 저장하지 않는다.
uint32_t lastImu = 0;
uint32_t lastGyroMs = 0;
bool gyroStarted = false;  // 첫 번째 IMU 읽기 전에는 적분하지 않는다
uint32_t lastStop = 0;
uint32_t lastStatus = 0;
uint32_t lastUi = 0;
uint32_t lastBattery = 0;

ImuSample imuSample = {};
float tiltDeg = NAN;
float gyroDeg = 0.0f;
int batteryLevel = 0;
bool charging = false;
bool motorOk = true;

void scanI2c() {
  bool found[120] = {};
  M5.In_I2C.scanID(found, bala::kI2cFreq);
  Serial.print("I2C devices:");
  for (int i = 8; i < 120; ++i) {
    if (found[i]) Serial.printf(" 0x%02X", i);
  }
  Serial.println();
}

// 2단계 그래프 도구가 key=value로 나눠 읽는 상태 줄. 형식을 바꾸지 않는다.
void printStatus(Mode mode) {
  char tiltText[16];
  char gyroText[16];

  if (isnan(tiltDeg)) {
    snprintf(tiltText, sizeof(tiltText), "nan");
  } else {
    snprintf(tiltText, sizeof(tiltText), "%.2f", tiltDeg);
  }

  if (isnan(gyroDeg)) {
    snprintf(gyroText, sizeof(gyroText), "nan");
  } else {
    snprintf(gyroText, sizeof(gyroText), "%.2f", gyroDeg);
  }

  Serial.printf(
      "t=%lu mode=%s ax=%.3f ay=%.3f az=%.3f gx=%.2f gy=%.2f gz=%.2f tilt=%s bat=%d chg=%d "
      "motor=%s gyro=%s\n",
      (unsigned long)millis(), modeName(mode), imuSample.ax, imuSample.ay, imuSample.az,
      imuSample.gx, imuSample.gy, imuSample.gz, tiltText, batteryLevel, charging ? 1 : 0,
      motorOk ? "ok" : "fail", gyroText);
}

}  // namespace

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  bala::stopMotors();  // 가장 먼저 멈춘다

  Serial.begin(115200);
  M5.Display.setBrightness(40);

  uiBegin();
  scanI2c();
  imuBegin();

  // 첫 상태 줄이 잔량 0으로 나가지 않도록 한 번 읽어 둔다.
  batteryLevel = M5.Power.getBatteryLevel();
  charging = M5.Power.isCharging() == m5::Power_Class::is_charging;
}

void loop() {
  M5.update();
  const uint32_t now = millis();

  if (now - lastImu >= kImuIntervalMs) {
    // tilt: 가속도로 구한 각도
    lastImu = now;
    imuSample = imuRead();
    tiltDeg = tiltFromAccel(imuSample.ax, imuSample.ay, imuSample.az);

    // 자이로 적분: 각도 += 회전 속도 × 지난 시간 (SCRUM-371, 보정 없이 드리프트 관찰)
    if (imuSample.ok) {          // 읽기 실패면 gx를 믿을 수 없으니 건너뛴다
      if (!gyroStarted) {        // 첫 읽기: 시각만 기억한다(dt가 부팅 후 전체 시간이 되지 않게)
        gyroStarted = true;
      } else {
        const float dtSec = (imuSample.tMs - lastGyroMs) / 1000.0f;
        const float rateDegPerSec = -imuSample.gx;  // 앞으로 기울 때 gx가 음수(실측)
        gyroDeg = gyroDeg + rateDegPerSec * dtSec;
      }
      lastGyroMs = imuSample.tMs;
    }
  }

  if (now - lastStop >= kStopIntervalMs) {
    lastStop = now;
    motorOk = bala::stopMotors();  // 모드와 상관없이 항상 정지
  }

  if (now - lastBattery >= kBatteryIntervalMs) {
    lastBattery = now;
    batteryLevel = M5.Power.getBatteryLevel();
    charging = M5.Power.isCharging() == m5::Power_Class::is_charging;
  }

  if (M5.BtnB.wasPressed()) {
    wiredOn = !wiredOn;
    Serial.printf("wired: %s\n", wiredOn ? "on" : "off");
  }

  const Mode mode = decideMode(wiredOn, charging);

  if (now - lastStatus >= kStatusIntervalMs) {
    lastStatus = now;
    printStatus(mode);
  }

  if (now - lastUi >= kUiIntervalMs) {
    lastUi = now;
    UiState state;
    state.mode = mode;
    state.imu = imuSample;
    state.tiltDeg = tiltDeg;
    state.batteryLevel = batteryLevel;
    state.charging = charging;
    state.motorOk = motorOk;
    uiDraw(state);
  }

  if (M5.BtnA.wasPressed()) {
    screenOn = !screenOn;
    uiSetScreenOn(screenOn);
  }

  delay(1);
}
