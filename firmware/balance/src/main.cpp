// Bala2 Fire 밸런싱 로봇 펌웨어 3단계 1회차(SCRUM-342).
// 제어 태스크(Core 1, 200Hz)가 IMU·각도·상보 필터를 계산해 스냅샷으로 게시하고,
// 화면/관리 태스크(Core 0)가 버튼·배터리·시리얼·화면을 맡는다.
// 모터는 NORMAL 모드에서 A를 길게 누르는 동안만 낮은 속도로 돈다(SCRUM-361 방향 시험).
// 그 밖에는 항상 0을 쓴다.
#include <M5Unified.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>
#include <stdio.h>

#include "bala_motor.h"
#include "cal_store.h"
#include "comp_filter.h"
#include "gyro_cal.h"
#include "i2c_lock.h"
#include "imu_reader.h"
#include "jitter.h"
#include "mode.h"
#include "net_task.h"
#include "shared_state.h"
#include "telemetry_packet.h"
#include "telemetry_queue.h"
#include "tilt.h"
#include "ui.h"

namespace {

constexpr uint32_t kControlPeriodMs = 5;     // 200Hz
constexpr uint32_t kMotorDivisor = 4;  // 200Hz / 4 = 50Hz로 모터 명령 쓰기·엔코더 읽기
// 방향 시험(SCRUM-361): A를 이만큼 누르고 있으면 시작, 누르는 동안 이 속도로 양쪽 바퀴를 돌린다.
constexpr uint32_t kMotorTestHoldMs = 500;
constexpr int16_t kMotorTestSpeed = 150;  // 1023 중 150(약 15%). bala::kMotorLimit보다 작다
// 데드맨 기한: 화면/관리 태스크(20ms 주기)가 갱신을 멈추면 이 시간 안에 모터가 멈춘다.
constexpr uint32_t kMotorTestLeaseMs = 100;
constexpr uint32_t kUiTaskPeriodMs = 20;
constexpr uint32_t kStatusIntervalMs = 100;
constexpr uint32_t kUiIntervalMs = 200;
constexpr uint32_t kBatteryIntervalMs = 1000;
constexpr uint32_t kJitterPrintIntervalMs = 1000;
constexpr uint32_t kTelemetryDivisor = 4;  // 200Hz / 4 = 50Hz 샘플
constexpr uint32_t kNetPrintIntervalMs = 1000;
// 상보 필터 계수: 200Hz에서 시간 상수 τ ≈ 0.99 × 0.005 / 0.01 = 0.495초.
// 100Hz에서 검증한 0.98(τ ≈ 0.49초, SCRUM-352)과 같은 시간 상수다.
constexpr float kFilterAlpha = 0.99f;

constexpr uint32_t kControlStackSize = 4096;
constexpr uint32_t kUiStackSize = 4096;
constexpr uint32_t kNetStackSize = 6144;
constexpr UBaseType_t kControlPriority = tskIDLE_PRIORITY + 3;
constexpr UBaseType_t kUiPriority = tskIDLE_PRIORITY + 1;
constexpr UBaseType_t kNetPriority = tskIDLE_PRIORITY + 1;
constexpr BaseType_t kControlCore = 1;
constexpr BaseType_t kUiCore = 0;
constexpr BaseType_t kNetCore = 0;

GyroOffset gyroOffset = {0.0f, 0.0f, 0.0f};  // deg/s, 보정으로 정한 값(제어 태스크만 읽는다)
CalSource calSource = CalSource::None;      // setup에서 정해진 뒤에는 바뀌지 않는다
int initBatteryLevel = 0;  // 화면/관리 태스크 시작값
UsbPowerState initUsbPower = UsbPowerState::Unknown;

// IP5306 충전 상태를 USB 전원 연결 상태로 변환한다(SCRUM-372).
// 만충(full)이어도 USB가 꽂혀 있으면 모터를 막아야 하므로 Full을 별도로 구분하고,
// 읽기 오류·미확정 등은 안전을 위해 Unknown(fail-safe)으로 반환한다.
UsbPowerState readUsbPowerState(int* rawOut = nullptr) {
  const m5::charge_state_t st = M5.Power.getChargeState();
  if (rawOut != nullptr) {
    *rawOut = static_cast<int>(st);
  }
  switch (st) {
    case m5::charge_state_t::charging: return UsbPowerState::Charging;
    case m5::charge_state_t::full: return UsbPowerState::Full;
    case m5::charge_state_t::not_charging:
    case m5::charge_state_t::discharging:
    case m5::charge_state_t::idle:
    case m5::charge_state_t::disabled: return UsbPowerState::Disconnected;
    case m5::charge_state_t::io_error:
    case m5::charge_state_t::undetermined:
    case m5::charge_state_t::not_initialized:
    case m5::charge_state_t::unsupported:
    default: return UsbPowerState::Unknown;
  }
}

// 부팅 직후 3초 동안 가만히 두고 자이로 오프셋을 잰다(SCRUM-350).
// 태스크를 띄우기 전 setup()에서 한 번만 돌므로 I2C 잠금이 필요 없다.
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
      bala::stopMotors();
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

// 2단계 그래프 도구가 key=value로 나눠 읽는 상태 줄. 키와 순서를 바꾸지 않는다.
void printStatus(Mode mode, const ControlSnapshot& snap, int batteryLevel, UsbPowerState usbPower) {
  char tiltText[16];
  char gyroText[16];
  char filtText[16];

  if (isnan(snap.tiltDeg)) {
    snprintf(tiltText, sizeof(tiltText), "nan");
  } else {
    snprintf(tiltText, sizeof(tiltText), "%.2f", snap.tiltDeg);
  }

  if (isnan(snap.gyroDeg)) {
    snprintf(gyroText, sizeof(gyroText), "nan");
  } else {
    snprintf(gyroText, sizeof(gyroText), "%.2f", snap.gyroDeg);
  }

  if (isnan(snap.filterDeg)) {
    snprintf(filtText, sizeof(filtText), "nan");
  } else {
    snprintf(filtText, sizeof(filtText), "%.2f", snap.filterDeg);
  }

  // 새 키는 맨 끝에만 덧붙인다(기존 키·순서는 그대로). enc_l·enc_r·mot_l·mot_r은 SCRUM-361.
  Serial.printf(
      "t=%lu mode=%s ax=%.3f ay=%.3f az=%.3f gx=%.2f gy=%.2f gz=%.2f tilt=%s bat=%d chg=%d "
      "motor=%s gyro=%s cal=%s filt=%s enc_l=%ld enc_r=%ld mot_l=%d mot_r=%d\n",
      (unsigned long)millis(), modeName(mode), snap.imu.ax, snap.imu.ay, snap.imu.az, snap.imu.gx,
      snap.imu.gy, snap.imu.gz, tiltText, batteryLevel, isUsbPowerConnected(usbPower) ? 1 : 0,
      snap.motorOk ? "ok" : "fail", gyroText, calSourceName(snap.cal), filtText, (long)snap.encL,
      (long)snap.encR, (int)snap.motorL, (int)snap.motorR);
}

// 제어 태스크: Core 1 고정, 200Hz. IMU 읽기·각도·상보 필터를 로컬에서 끝내고
// 스냅샷 한 번으로 게시한다. 모터 명령 쓰기·엔코더 읽기는 4틱(50Hz)마다 한다.
void controlTask(void*) {
  float gyroDeg = 0.0f;   // 자이로만 쌓은 각도(드리프트 비교용으로 남겨 둔다)
  float filterDeg = NAN;  // 상보 필터 각도. 첫 샘플에서 가속도 각도로 시작한다
  bool gyroStarted = false;
  uint32_t lastGyroUs = 0;
  uint32_t prevTickUs = 0;
  bool hasPrevTick = false;
  uint32_t motorTicks = kMotorDivisor;  // 첫 틱에서 바로 한 번 쓴다(정지)
  int16_t motorL = 0;
  int16_t motorR = 0;
  int32_t encL = 0;
  int32_t encR = 0;
  uint32_t seq = 0;
  uint32_t telemetryTicks = 0;
  bool motorOk = true;

  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(kControlPeriodMs));

    const uint32_t nowUs = micros();
    if (hasPrevTick) {
      sharedRecordJitter(nowUs - prevTickUs);
    }
    prevTickUs = nowUs;
    hasPrevTick = true;

    // IMU는 내부 I2C를 쓰므로 잠금 안에서 읽는다. 못 잠그면 이번 틱은 실패 샘플로 둔다.
    ImuSample s = {};
    {
      I2cGuard guard;
      if (guard.locked()) {
        s = imuRead();
      }
    }

    // tilt: 가속도로 구한 각도
    const float tiltDeg = tiltFromAccel(s.ax, s.ay, s.az);

    // 자이로 적분: 각도 += 회전 속도 × 지난 시간 (SCRUM-371, 보정 없이 드리프트 관찰)
    if (s.ok) {          // 읽기 실패면 gx를 믿을 수 없으니 건너뛴다
      if (!gyroStarted) {  // 첫 읽기: 시각만 기억한다(dt가 부팅 후 전체 시간이 되지 않게)
        gyroStarted = true;
        filterDeg = tiltDeg;  // 필터는 가속도 각도에서 시작한다(NAN이면 다음 걸음에서 다시 시도)
      } else {
        const float dtSec = (float)(nowUs - lastGyroUs) / 1000000.0f;
        const float rateDegPerSec = -(s.gx - gyroOffset.x);  // 앞으로 기울 때 gx가 음수(실측)
        gyroDeg = gyroDeg + rateDegPerSec * dtSec;

        // 상보 필터(SCRUM-351): 자이로로 예측하고 가속도 각도로 조금씩 바로잡는다
        filterDeg = compFilterStep(filterDeg, rateDegPerSec, dtSec, tiltDeg, kFilterAlpha);
      }
      lastGyroUs = nowUs;
    }

    // 모터: 50Hz로 명령을 쓰고 엔코더를 읽는다. 돌려도 되는 조건은 매번 새로 판단한다.
    //  - NORMAL 모드(USB 분리·유선 모드 꺼짐)일 때만
    //  - 화면/관리 태스크가 갱신한 데드맨 기한이 아직 남아 있을 때만
    // 둘 중 하나라도 아니면 0을 쓴다. 이번 틱에 못 잠그면 다음 50Hz 차례에 다시 쓴다.
    ++motorTicks;
    if (motorTicks >= kMotorDivisor) {
      motorTicks = 0;
      const UiMeta meta = sharedReadUiMeta();
      const uint32_t until = sharedReadMotorTestUntil();
      const bool testActive =
          until != 0 && (int32_t)(until - millis()) > 0;  // millis 넘침(49일)에도 맞게 차이로 비교
      const int16_t cmd = (motorsAllowed(meta.mode) && testActive) ? kMotorTestSpeed : 0;
      I2cGuard guard;
      if (guard.locked()) {
        motorOk = bala::setMotorSpeed(cmd, cmd, &motorL, &motorR);
        if (!motorOk) {
          motorL = 0;  // 쓰기에 실패하면 보드가 무엇을 받았는지 모른다. 표시는 0으로 둔다
          motorR = 0;
        }
        int32_t l = 0;
        int32_t r = 0;
        if (bala::readEncoders(l, r)) {
          encL = l;
          encR = r;
        }
      } else {
        motorOk = false;
      }
    }

    ControlSnapshot snap = {++seq, s,      tiltDeg, gyroDeg, filterDeg, motorOk,
                            calSource, motorL, motorR,  encL,    encR};
    sharedPublishControl(snap);

    // 4틱마다(50Hz) 텔레메트리 샘플을 링 버퍼에 넣는다. Wi-Fi·I2C·동적 할당은 여기서 하지 않는다.
    ++telemetryTicks;
    if (telemetryTicks >= kTelemetryDivisor) {
      telemetryTicks = 0;
      const UiMeta meta = sharedReadUiMeta();
      TelemetrySample ts = {};
      ts.tMs = millis();
      ts.mode = telemetryModeCode(meta.mode);
      ts.tiltDeg = tiltDeg;
      ts.gyroDeg = gyroDeg;
      ts.filterDeg = filterDeg;
      ts.gx = s.gx;
      ts.batteryLevel = meta.batteryLevel;
      ts.jitterMaxUs = meta.lastJitterMaxUs;
      ts.encL = encL;
      ts.encR = encR;
      ts.motorL = motorL;
      ts.motorR = motorR;
      telemetryQueuePush(ts);
    }
  }
}

// 화면/관리 태스크: Core 0 고정, 20ms. 버튼·배터리·시리얼·화면·지터 요약을 맡는다.
void uiTask(void*) {
  bool screenOn = true;
  bool wiredOn = false;  // B 버튼 유선 모드. RAM에만 두고 저장하지 않는다.
  bool lastMotorTestHeld = false;
  int batteryLevel = initBatteryLevel;
  UsbPowerState usbPower = initUsbPower;
  uint32_t lastStatus = 0;
  uint32_t lastUi = 0;
  uint32_t lastBattery = 0;
  uint32_t lastJitter = millis();
  uint32_t lastJitterMaxUs = 0;
  uint32_t lastNetPrint = millis();
  Mode publishedMode = decideMode(wiredOn, usbPower);
  int publishedBattery = batteryLevel;
  sharedPublishUiMeta({publishedMode, publishedBattery, 0});

  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(kUiTaskPeriodMs));

    M5.update();
    const uint32_t now = millis();

    if (M5.BtnB.wasPressed()) {
      wiredOn = !wiredOn;
      Serial.printf("wired: %s\n", wiredOn ? "on" : "off");
    }

    // A: 짧게 누르면 화면 켜기/끄기(손을 뗄 때 판정), 길게 누르고 있으면 모터 방향 시험(SCRUM-361).
    // 누르는 동안 20ms마다 기한을 늘려 준다. 손을 떼면 갱신이 멈추고 기한이 지나 모터가 선다.
    if (M5.BtnA.wasClicked()) {
      screenOn = !screenOn;
      uiSetScreenOn(screenOn);
    }
    const bool motorTestHeld = M5.BtnA.pressedFor(kMotorTestHoldMs);
    if (motorTestHeld) {
      uint32_t until = now + kMotorTestLeaseMs;
      if (until == 0) until = 1;  // 0은 "시험 없음"이라 피한다
      sharedSetMotorTestUntil(until);
    } else {
      sharedSetMotorTestUntil(0);
    }
    if (motorTestHeld != lastMotorTestHeld) {
      lastMotorTestHeld = motorTestHeld;
      Serial.printf("motor_test: %s\n", motorTestHeld ? "held" : "released");
    }

    if (M5.BtnC.wasPressed()) {
      const bool nextOn = netToggleEnabled();
      Serial.printf("net: toggle %s\n", nextOn ? "on" : "off");
      if (nextOn && !netGetStatus().configured) {
        Serial.println("net: not configured (wifi_secrets.h)");
      }
    }

    // 배터리·충전은 전원 칩(0x75) I2C라 잠금 안에서 읽는다.
    bool usbPowerChanged = false;
    int rawChargeState = 0;
    if (now - lastBattery >= kBatteryIntervalMs) {
      lastBattery = now;
      I2cGuard guard;
      if (guard.locked()) {
        batteryLevel = M5.Power.getBatteryLevel();
        const UsbPowerState nextUsbPower = readUsbPowerState(&rawChargeState);
        if (nextUsbPower != usbPower) {
          usbPower = nextUsbPower;
          usbPowerChanged = true;
        }
      }
    }

    const Mode mode = decideMode(wiredOn, usbPower);

    // 제어 태스크가 텔레메트리 샘플에 쓸 메타데이터(mode·bat·jitter)를 갱신한다.
    bool metaChanged = false;
    if (mode != publishedMode) {
      publishedMode = mode;
      metaChanged = true;
    }
    if (batteryLevel != publishedBattery) {
      publishedBattery = batteryLevel;
      metaChanged = true;
    }
    if (metaChanged) {
      sharedPublishUiMeta({mode, batteryLevel, lastJitterMaxUs});
    }

    // 실기 검증용: USB 전원 상태가 바뀔 때마다 원시값과 모터 허용 여부를 남긴다.
    if (usbPowerChanged) {
      Serial.printf("usb_power: %s (raw=%d) motors_allowed=%d\n", usbPowerStateName(usbPower),
                    rawChargeState, motorsAllowed(mode) ? 1 : 0);
    }

    if (now - lastStatus >= kStatusIntervalMs) {
      lastStatus = now;
      const ControlSnapshot snap = sharedReadControl();
      printStatus(mode, snap, batteryLevel, usbPower);
    }

    if (now - lastUi >= kUiIntervalMs) {
      lastUi = now;
      const ControlSnapshot snap = sharedReadControl();
      UiState state;
      state.mode = mode;
      state.imu = snap.imu;
      state.tiltDeg = snap.tiltDeg;
      state.batteryLevel = batteryLevel;
      state.usbPower = usbPower;
      state.motorOk = snap.motorOk;
      state.motorL = snap.motorL;
      state.motorR = snap.motorR;
      state.encL = snap.encL;
      state.encR = snap.encR;
      state.cal = snap.cal;
      const NetStatus ns = netGetStatus();
      state.netEnabled = ns.enabled;
      state.netState = ns.state;
      state.netRssi = ns.rssi;
      state.netTxPackets = ns.txPackets;
      uiDraw(state);
    }

    // 제어 주기 지터 요약(SCRUM-355). 상태 줄과 별개의 줄로 낸다.
    if (now - lastJitter >= kJitterPrintIntervalMs) {
      lastJitter = now;
      const JitterSummary js = sharedTakeJitterSummary();
      lastJitterMaxUs = js.maxUs;
      sharedPublishUiMeta({mode, batteryLevel, lastJitterMaxUs});
      Serial.printf("jitter: n=%lu min_us=%lu avg_us=%lu max_us=%lu over=%lu screen=%d\n",
                    (unsigned long)js.count, (unsigned long)js.minUs, (unsigned long)js.avgUs,
                    (unsigned long)js.maxUs, (unsigned long)js.overCount, screenOn ? 1 : 0);
    }

    // 네트워크 통계(SCRUM-357). 기존 상태 줄·지터 줄과 별개로 1초마다 한 줄.
    if (now - lastNetPrint >= kNetPrintIntervalMs) {
      lastNetPrint = now;
      const NetStatus ns = netGetStatus();
      Serial.printf("net: enabled=%d state=%s rssi=%d tx_pkt=%lu drop=%lu q=%u\n",
                    ns.enabled ? 1 : 0, netStateName(ns.state), ns.rssi,
                    (unsigned long)ns.txPackets, (unsigned long)ns.dropSamples,
                    (unsigned)ns.queueDepth);
    }
  }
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
  initBatteryLevel = M5.Power.getBatteryLevel();
  int initRawChargeState = 0;
  initUsbPower = readUsbPowerState(&initRawChargeState);
  const Mode initMode = decideMode(false, initUsbPower);
  Serial.printf("usb_power: %s (raw=%d) motors_allowed=%d\n", usbPowerStateName(initUsbPower),
                initRawChargeState, motorsAllowed(initMode) ? 1 : 0);

  // 태스크를 띄우기 전에 I2C 뮤텍스와 공유 상태를 준비한다.
  if (!i2cLockInit()) {
    Serial.println("i2c lock init failed");
  }
  sharedStateInit(calSource);

  // 텔레메트리 준비: 초기 메타데이터 → 링 버퍼 → Wi-Fi 상태(netTask 생성 전에 한 번).
  sharedPublishUiMeta({initMode, initBatteryLevel, 0});
  telemetryQueueInit();
  netInit();

  if (xTaskCreatePinnedToCore(controlTask, "ctrl", kControlStackSize, nullptr, kControlPriority,
                              nullptr, kControlCore) != pdPASS) {
    Serial.println("control task create failed");
  }
  if (xTaskCreatePinnedToCore(uiTask, "ui", kUiStackSize, nullptr, kUiPriority, nullptr,
                              kUiCore) != pdPASS) {
    Serial.println("ui task create failed");
  }
  if (xTaskCreatePinnedToCore(netTask, "net", kNetStackSize, nullptr, kNetPriority, nullptr,
                              kNetCore) != pdPASS) {
    Serial.println("net task create failed");
  }
}

void loop() {
  // Arduino 기본 loop() 태스크는 Core 1에서 돈다. 제어 태스크에게 Core 1을 비워 준다.
  vTaskDelete(nullptr);
}
