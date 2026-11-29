// Bala2 Fire 밸런싱 로봇 펌웨어 1단계 1회차.
// IMU를 읽어 화면과 시리얼로 보여 주고, 모터는 모드와 상관없이 항상 정지 상태로 둔다.
#include <M5Unified.h>
#include <math.h>
#include <stdio.h>

#include "bala_motor.h"
#include "cal_store.h"
#include "comp_filter.h"
#include "gyro_cal.h"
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
// 상보 필터 계수: 자이로 예측 98%, 가속도 각도 2%. 100Hz에서 시간 상수 약 0.5초(SCRUM-351).
constexpr float kFilterAlpha = 0.98f;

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
float gyroDeg = 0.0f;   // 자이로만 쌓은 각도(드리프트 비교용으로 남겨 둔다)
float filterDeg = NAN;  // 상보 필터 각도. 첫 샘플에서 가속도 각도로 시작한다
GyroOffset gyroOffset = {0.0f, 0.0f, 0.0f};  // deg/s, 보정으로 정한 값
CalSource calSource = CalSource::None;
int batteryLevel = 0;
bool charging = false;
bool motorOk = true;

// 부팅 직후 3초 동안 가만히 두고 자이로 오프셋을 잰다(SCRUM-350).
// 판단 함수(computeGyroStats/isStill)는 사용자가 작성하므로, 지금은 항상 "움직였다"로
// 판정되어 저장값이 있으면 그 값을, 없으면 0을 쓴다.
void runGyroCalibration() {
  // 버튼을 떼는 순간의 흔들림이 0.5초 버림 구간을 넘겨 측정에 섞이는 일이 있어,
  // 버리는 구간을 1초로 늘리고 측정 3초를 그 뒤에 둔다(전체 4초, 사용자 결정 2026-11-29).
  constexpr uint32_t kCalDurationMs = 4000;
  constexpr uint32_t kCalSettleMs = 1000;  // 손 떨림이 가라앉을 때까지 버리는 구간
  constexpr uint32_t kCalSampleIntervalMs = 10;
  constexpr uint32_t kCalStopIntervalMs = 200;
  constexpr uint32_t kCalUiIntervalMs = 100;
  constexpr int kCalMaxSamples = 400;  // 3초 × 약 98Hz ≈ 290개, 여유를 둔다

  static float calGx[kCalMaxSamples];
  static float calGy[kCalMaxSamples];
  static float calGz[kCalMaxSamples];
  int count = 0;

  const uint32_t start = millis();
  uint32_t lastSample = start;
  uint32_t lastStop = start - kCalStopIntervalMs;  // 첫 반복에서 바로 한 번 정지시킨다
  uint32_t lastUi = start - kCalUiIntervalMs;  // 시작하자마자 한 번 그린다
  int lastSecondsDrawn = -1;

  while (millis() - start < kCalDurationMs) {
    M5.update();
    const uint32_t now = millis();
    const uint32_t elapsed = now - start;

    // 보정 중에도 모터 정지 명령은 200ms마다 계속 보낸다.
    if (now - lastStop >= kCalStopIntervalMs) {
      lastStop = now;
      motorOk = bala::stopMotors();
    }

    // IMU는 10ms마다 읽고, 앞 500ms 샘플은 버린 뒤 ok인 샘플만 모은다.
    if (now - lastSample >= kCalSampleIntervalMs) {
      lastSample = now;
      const ImuSample s = imuRead();
      if (elapsed >= kCalSettleMs && s.ok && count < kCalMaxSamples) {
        calGx[count] = s.gx;
        calGy[count] = s.gy;
        calGz[count] = s.gz;
        ++count;
      }
    }

    // 남은 초(3, 2, 1, 올림)가 바뀔 때만 다시 그린다.
    // 화면 전체를 옮기는 데 시간이 걸려, 100ms마다 그리면 IMU 읽기가 밀려 샘플이 약 175개로 줄었다(실측).
    const int secondsLeft = (int)((kCalDurationMs - elapsed + 999) / 1000);
    if (secondsLeft != lastSecondsDrawn && now - lastUi >= kCalUiIntervalMs) {
      lastUi = now;
      lastSecondsDrawn = secondsLeft;
      uiDrawCalibration(secondsLeft);
    }

    delay(1);
  }

  // 판정 순서: 측정 성공 → 저장값 → 0. 측정에 성공했을 때만 NVS에 쓴다.
  const GyroStats stats = computeGyroStats(calGx, calGy, calGz, count);
  const bool still = isStill(stats);
  Serial.printf(
      "gyro cal stats: n=%d mean=%.3f,%.3f,%.3f std=%.3f,%.3f,%.3f maxdev=%.3f,%.3f,%.3f "
      "still=%d reason=%s\n",
      stats.count, stats.meanX, stats.meanY, stats.meanZ, stats.stdX, stats.stdY, stats.stdZ,
      stats.maxDevX, stats.maxDevY, stats.maxDevZ, still ? 1 : 0, stillFailReason(stats));

  if (still) {
    gyroOffset = GyroOffset{stats.meanX, stats.meanY, stats.meanZ};
    calSource = CalSource::Measured;
    saveGyroOffset(gyroOffset);
  } else {
    GyroOffset stored = {};
    if (loadGyroOffset(stored)) {
      gyroOffset = stored;
      calSource = CalSource::Stored;
    } else {
      gyroOffset = GyroOffset{0.0f, 0.0f, 0.0f};
      calSource = CalSource::None;
    }
  }

  Serial.printf("gyro offset: x=%.3f y=%.3f z=%.3f source=%s\n", gyroOffset.x, gyroOffset.y,
                gyroOffset.z, calSourceName(calSource));
}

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
  char filtText[16];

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

  if (isnan(filterDeg)) {
    snprintf(filtText, sizeof(filtText), "nan");
  } else {
    snprintf(filtText, sizeof(filtText), "%.2f", filterDeg);
  }

  // filt=는 맨 끝에만 덧붙인다(기존 키·순서는 그대로)
  Serial.printf(
      "t=%lu mode=%s ax=%.3f ay=%.3f az=%.3f gx=%.2f gy=%.2f gz=%.2f tilt=%s bat=%d chg=%d "
      "motor=%s gyro=%s cal=%s filt=%s\n",
      (unsigned long)millis(), modeName(mode), imuSample.ax, imuSample.ay, imuSample.az,
      imuSample.gx, imuSample.gy, imuSample.gz, tiltText, batteryLevel, charging ? 1 : 0,
      motorOk ? "ok" : "fail", gyroText, calSourceName(calSource), filtText);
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

  // 켤 때마다 3초 동안 자이로 오프셋을 잰다(보정 중에도 모터는 정지).
  runGyroCalibration();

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
        filterDeg = tiltDeg;     // 필터는 가속도 각도에서 시작한다(NAN이면 다음 걸음에서 다시 시도)
      } else {
        const float dtSec = (imuSample.tMs - lastGyroMs) / 1000.0f;
        const float rateDegPerSec = -(imuSample.gx - gyroOffset.x);  // 앞으로 기울 때 gx가 음수(실측)
        gyroDeg = gyroDeg + rateDegPerSec * dtSec;

        // 상보 필터(SCRUM-351): 자이로로 예측하고 가속도 각도로 조금씩 바로잡는다
        filterDeg = compFilterStep(filterDeg, rateDegPerSec, dtSec, tiltDeg, kFilterAlpha);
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
    state.cal = calSource;
    uiDraw(state);
  }

  if (M5.BtnA.wasPressed()) {
    screenOn = !screenOn;
    uiSetScreenOn(screenOn);
  }

  delay(1);
}
