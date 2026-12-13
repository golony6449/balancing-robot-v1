// Bala2 Fire 밸런싱 로봇 펌웨어 3단계 1회차(SCRUM-342).
// 제어 태스크(Core 1, 200Hz)가 IMU·각도·상보 필터를 계산해 스냅샷으로 게시하고,
// 화면/관리 태스크(Core 0)가 버튼·배터리·시리얼·화면을 맡는다.
// 모터는 NORMAL 모드에서 A를 길게(0.5초) 눌러 밸런싱을 켜면 각도 PID(SCRUM-364) 출력으로 돌고(토글 유지),
// 도는 중 A·B·C 아무 버튼이나 누르면 비상 정지한다(SCRUM-365).
// 모든 모터 명령은 안전 게이트(motor_safety, SCRUM-362)를 거친다. 막히면 적분을 리셋하고 항상 0을 쓴다.
#include <M5Unified.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <math.h>
#include <stdio.h>

#include "angle_pid.h"
#include "bala_motor.h"
#include "balance_toggle.h"
#include "cal_store.h"
#include "comp_filter.h"
#include "drive_cmd.h"
#include "gyro_cal.h"
#include "i2c_lock.h"
#include "imu_reader.h"
#include "jitter.h"
#include "mode.h"
#include "motor_safety.h"
#include "net_task.h"
#include "pid_protocol.h"
#include "pid_service.h"
#include "shared_state.h"
#include "speed_loop.h"
#include "wheel_speed.h"
#include "telemetry_packet.h"
#include "telemetry_queue.h"
#include "tilt.h"
#include "ui.h"

namespace {

constexpr uint32_t kControlPeriodMs = 5;     // 200Hz
// 200Hz / 1 = 200Hz 안전 게이트·각도 PID·모터 명령 쓰기(SCRUM-364). 실측 지터가 넘치면 2(100Hz)로 조정한다.
constexpr uint32_t kMotorCmdDivisor = 1;
constexpr uint32_t kEncoderDivisor = 4;  // 200Hz / 4 = 50Hz 엔코더 읽기
// 밸런싱 시작(SCRUM-365): A를 이만큼 길게 누르면 밸런싱 토글이 켜져 각도 PID 출력으로 모터를 돌린다.
constexpr uint32_t kMotorTestHoldMs = 500;
// 임대(lease) 기한: 화면/관리 태스크(20ms 주기)가 갱신을 멈추면 이 시간 안에 모터가 스스로 멈춘다.
constexpr uint32_t kMotorTestLeaseMs = 100;
constexpr uint32_t kUiTaskPeriodMs = 20;
constexpr uint32_t kStatusIntervalMs = 100;
constexpr uint32_t kUiIntervalMs = 200;
constexpr uint32_t kBatteryIntervalMs = 1000;
constexpr uint32_t kJitterPrintIntervalMs = 1000;
constexpr uint32_t kTelemetryDivisor = 4;  // 200Hz / 4 = 50Hz 샘플
constexpr uint32_t kNetPrintIntervalMs = 1000;
// 벤치용 시리얼 PID 명령(SCRUM-363): 128B 고정 줄 버퍼, 틱당 최대 소비 바이트 상한.
constexpr size_t kSerialPidLineBufSize = 128;
constexpr size_t kSerialPidMaxBytesPerTick = 256;
// C 버튼(SCRUM-362): 짧게 딸깍 = 비상 정지 해제, 이만큼 길게 누르면 네트워크 켜기/끄기.
constexpr uint32_t kNetToggleHoldMs = 1000;
// 제어 루프 감시(SCRUM-362): 제어 태스크의 seq가 이 시간 넘게 그대로면 멈춘 것으로 본다.
// 제어 주기 5ms의 20배. 화면을 그리는 동안 화면 태스크가 늦어져도 seq 변화로 판단하므로 오탐이 없다.
constexpr uint32_t kControlStallMs = 100;
// 멈춘 동안 화면/관리 태스크가 모터 정지 명령을 이 간격으로 다시 쓴다.
constexpr uint32_t kStallStopIntervalMs = 200;
// 상보 필터 계수: 200Hz에서 시간 상수 τ ≈ 0.99 × 0.005 / 0.01 = 0.495초.
// 100Hz에서 검증한 0.98(τ ≈ 0.49초, SCRUM-352)과 같은 시간 상수다.
constexpr float kFilterAlpha = 0.99f;

constexpr uint32_t kControlStackSize = 4096;
constexpr uint32_t kUiStackSize = 4096;
// SCRUM-438: 14열 텔레메트리 조립 버퍼(768→1024B)·조종 수신 버퍼·mDNS 시작이 더해져 여유를 늘렸다.
constexpr uint32_t kNetStackSize = 8192;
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

  // 새 키는 맨 끝에만 덧붙인다(기존 키·순서는 그대로). enc_l·enc_r·mot_l·mot_r은 SCRUM-361,
  // tilt_off는 SCRUM-367 속도 루프가 목표 각도에 더한 보정값이다.
  // drv_v·drv_w·drv는 SCRUM-438 조종 목표(자르고·게이트·데드맨을 거친 값)와 그 이유다.
  Serial.printf(
      "t=%lu mode=%s ax=%.3f ay=%.3f az=%.3f gx=%.2f gy=%.2f gz=%.2f tilt=%s bat=%d chg=%d "
      "motor=%s gyro=%s cal=%s filt=%s enc_l=%ld enc_r=%ld mot_l=%d mot_r=%d safety=%s "
      "spd_raw=%.1f spd=%.1f tilt_off=%.2f drv_v=%.2f drv_w=%.1f drv=%s\n",
      (unsigned long)millis(), modeName(mode), snap.imu.ax, snap.imu.ay, snap.imu.az, snap.imu.gx,
      snap.imu.gy, snap.imu.gz, tiltText, batteryLevel, isUsbPowerConnected(usbPower) ? 1 : 0,
      snap.motorOk ? "ok" : "fail", gyroText, calSourceName(snap.cal), filtText, (long)snap.encL,
      (long)snap.encR, (int)snap.motorL, (int)snap.motorR, safetyReasonName(snap.safetyReason),
      snap.wheelSpeedRawCps, snap.wheelSpeedCps, snap.tiltOffsetDeg, snap.driveSpeedRps,
      snap.driveTurnDps, driveReasonName(snap.driveReason));
}

// 안전 게이트 이유가 바뀔 때 시리얼에 한 줄씩 남긴다(SCRUM-362). 화면/관리 태스크에서만 부른다.
void printSafetyTransition(SafetyReason from, SafetyReason to, float filterDeg) {
  if (from == to) return;
  if (from == SafetyReason::EStop) Serial.println("safety: estop clear");
  switch (to) {
    case SafetyReason::EStop:
      Serial.println("safety: estop");
      break;
    case SafetyReason::Tilt:
      Serial.printf("safety: trip tilt filt=%.1f\n", filterDeg);
      break;
    case SafetyReason::Sensor:
      Serial.println("safety: trip sensor");
      break;
    case SafetyReason::Rearm:
      Serial.println("safety: wait release");  // 래치는 풀렸고 A를 한 번 떼야 돈다
      break;
    case SafetyReason::None:
    case SafetyReason::Mode:
      if (from == SafetyReason::Tilt || from == SafetyReason::Sensor ||
          from == SafetyReason::Rearm) {
        Serial.println("safety: rearm");
      }
      break;
  }
}

// 벤치용 논블로킹 시리얼 PID 명령 처리(SCRUM-363). uiTask에서만 호출한다.
// 128B를 초과한 줄은 overflow 상태로 표시해 개행까지 통째로 버려 잘린 명령 오해를 막는다.
void pollSerialPidCommand(char* lineBuf, size_t& lineLen, bool& lineOverflow) {
  size_t consumed = 0;
  while (Serial.available() > 0 && consumed < kSerialPidMaxBytesPerTick) {
    const int rawByte = Serial.read();
    if (rawByte < 0) break;
    ++consumed;
    const char c = static_cast<char>(rawByte);

    if (c == '\n' || c == '\r') {
      if (lineOverflow) {
        lineBuf[lineLen] = '\0';
        const char* p = lineBuf;
        while (*p == ' ' || *p == '\t') ++p;
        const bool looksLikePid =
            (p[0] == 'p' && p[1] == 'i' && p[2] == 'd' &&
             (p[3] == '\0' || p[3] == ' ' || p[3] == '\t'));
        lineLen = 0;
        lineOverflow = false;
        if (looksLikePid) {
          Serial.println("pid: err reason=invalid_syntax");
        }
      } else if (lineLen > 0) {
        lineBuf[lineLen] = '\0';
        lineLen = 0;

        PidOp op = PidOp::Get;
        PidPatch patch = {};
        const SerialPidParseResult parseRes = pidParseSerialLine(lineBuf, op, patch);
        if (parseRes == SerialPidParseResult::NotPid) {
          continue;
        }
        if (parseRes == SerialPidParseResult::InvalidSyntax) {
          Serial.println("pid: err reason=invalid_syntax");
          continue;
        }
        if (parseRes == SerialPidParseResult::InvalidParam) {
          Serial.println("pid: err reason=invalid_param");
          continue;
        }
        if (parseRes == SerialPidParseResult::OutOfRange) {
          Serial.println("pid: err reason=out_of_range");
          continue;
        }

        const PidExecResult execRes = pidServiceExecute(op, patch);
        if (execRes.ok) {
          Serial.printf(
              "pid: ok rev=%lu kp=%.4f ki=%.4f kd=%.4f target_deg=%.4f vkp=%.4f vki=%.4f "
              "persisted=%d\n",
              (unsigned long)execRes.params.revision, execRes.params.kp, execRes.params.ki,
              execRes.params.kd, execRes.params.targetDeg, execRes.params.vkp, execRes.params.vki,
              execRes.params.persisted ? 1 : 0);
        } else {
          Serial.printf("pid: err reason=%s\n", pidErrorName(execRes.err));
        }
      }
      continue;
    }

    if (!lineOverflow) {
      if (lineLen + 1 < kSerialPidLineBufSize) {
        lineBuf[lineLen++] = c;
      } else {
        lineOverflow = true;
      }
    }
  }
}

// 제어 태스크: Core 1 고정, 200Hz. IMU 읽기·각도·상보 필터를 로컬에서 끝내고
// 스냅샷 한 번으로 게시한다. 모터 명령 쓰기는 매 틱(200Hz), 엔코더 읽기는 4틱(50Hz)마다 한다.
void controlTask(void*) {
  float gyroDeg = 0.0f;   // 자이로만 쌓은 각도(드리프트 비교용으로 남겨 둔다)
  float filterDeg = NAN;  // 상보 필터 각도. 첫 샘플에서 가속도 각도로 시작한다
  bool gyroStarted = false;
  uint32_t lastGyroUs = 0;
  uint32_t prevTickUs = 0;
  bool hasPrevTick = false;
  uint32_t motorCmdTicks = kMotorCmdDivisor;  // 첫 틱에서 바로 한 번 쓴다(정지)
  uint32_t encoderTicks = kEncoderDivisor;    // 첫 틱에서 바로 한 번 읽는다
  int16_t motorL = 0;
  int16_t motorR = 0;
  int32_t encL = 0;
  int32_t encR = 0;
  // 바퀴 속도(SCRUM-366): 엔코더 읽기가 성공한 차례마다 실측 dt로 차분한다.
  WheelSpeedState wheelSpeedState = {};
  wheelSpeedReset(wheelSpeedState);
  uint32_t lastEncUs = 0;
  bool hasLastEnc = false;
  float wheelSpeedRawCps = 0.0f;
  float wheelSpeedCps = 0.0f;
  // 속도·위치 PI(SCRUM-367). 안전 게이트가 허용할 때만 적분하고, 막히면 매 틱 리셋한다.
  SpeedLoopState speedLoopState = {};
  speedLoopReset(speedLoopState);
  float tiltOffsetDeg = 0.0f;
  uint32_t seq = 0;
  uint32_t telemetryTicks = 0;
  bool motorOk = true;
  // 각도 PID(SCRUM-364) 적분 상태. 안전 게이트가 막으면 매 틱 리셋한다.
  AnglePidState pidState = {};
  anglePidReset(pidState);
  float pidDtAccumSec = 0.0f;  // 모터 명령 차례 사이에 쌓인 dt. 쓸 때마다 0으로 되돌린다
  // 안전 게이트(SCRUM-362). 시작 시점의 비상 정지 카운터를 "이미 본 값"으로 둔다.
  SafetyState safety;
  {
    const EstopCounts counts = sharedReadEstopCounts();
    safetyInit(safety, counts.estop, counts.clear);
  }
  SafetyOutput safetyOut = {false, SafetyReason::Rearm};
  // 조종 목표 상태(SCRUM-438). 부팅 직후에는 중립 명령을 먼저 받아야 한다(Rearm).
  DriveState driveState;
  driveStateInit(driveState);
  uint32_t driveRxSeen = sharedReadDriveCmd().rxCount;
  DriveOutput drive = {0.0f, 0.0f, DriveReason::Rearm};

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
    bool hasRate = false;  // 이번 틱에 유효한 각속도(= 두 번째 유효 샘플부터)가 있는지
    float rateDegPerSec = 0.0f;
    if (s.ok) {          // 읽기 실패면 gx를 믿을 수 없으니 건너뛴다
      if (!gyroStarted) {  // 첫 읽기: 시각만 기억한다(dt가 부팅 후 전체 시간이 되지 않게)
        gyroStarted = true;
        filterDeg = tiltDeg;  // 필터는 가속도 각도에서 시작한다(NAN이면 다음 걸음에서 다시 시도)
      } else {
        const float dtSec = (float)(nowUs - lastGyroUs) / 1000000.0f;
        rateDegPerSec = -(s.gx - gyroOffset.x);  // 앞으로 기울 때 gx가 음수(실측)
        gyroDeg = gyroDeg + rateDegPerSec * dtSec;

        // 상보 필터(SCRUM-351): 자이로로 예측하고 가속도 각도로 조금씩 바로잡는다
        filterDeg = compFilterStep(filterDeg, rateDegPerSec, dtSec, tiltDeg, kFilterAlpha);
        hasRate = true;
        pidDtAccumSec += dtSec;
      }
      lastGyroUs = nowUs;
    }

    // SCRUM-364: 제어 틱마다 PID 설정(NVS 값 스냅샷)을 읽는다.
    const PidParams pid = sharedReadPidParams();

    // 모터: 200Hz로 안전 게이트를 거쳐 각도 PID 출력을 쓰고, 50Hz로 엔코더를 읽는다.
    // 돌려도 되는 조건은 매번 안전 게이트가 판단한다.
    //  - NORMAL 모드(USB 분리·유선 모드 꺼짐), IMU·각도 유효, 기울기·비상 정지 래치 없음
    //  - 화면/관리 태스크가 갱신한 밸런싱 임대(lease) 기한이 아직 남아 있음(= 요청)
    // 게이트가 막으면 적분을 리셋하고 0을 쓴다. 이번 틱에 못 잠그면 다음 차례에 다시 쓴다.
    ++motorCmdTicks;
    if (motorCmdTicks >= kMotorCmdDivisor) {
      motorCmdTicks = 0;
      const float pidDtSec = pidDtAccumSec;  // 이번 명령에 쓸 dt. 정지 뒤에도 1주기 값만 들어간다
      pidDtAccumSec = 0.0f;
      const UiMeta meta = sharedReadUiMeta();
      const uint32_t until = sharedReadMotorTestUntil();
      const bool testActive =
          until != 0 && (int32_t)(until - millis()) > 0;  // millis 넘침(49일)에도 맞게 차이로 비교
      const EstopCounts counts = sharedReadEstopCounts();
      const SafetyInput in = {meta.mode, s.ok, filterDeg, testActive, counts.estop, counts.clear};
      safetyOut = safetyStep(safety, in);

      // 조종 목표(SCRUM-438): netTask가 새로 게시한 명령이 있으면 목표 상태에 넣고, 안전 게이트
      // 판단을 넣어 한 걸음 진행한다. 게이트가 막히면 목표도 0이다. 조종 목표는 게이트를 열거나
      // 우회하지 못하며, 이번 변경에서는 모터 명령에 쓰지 않는다(표시·텔레메트리만).
      {
        const DriveCmdShared rx = sharedReadDriveCmd();
        if (rx.rxCount != driveRxSeen) {
          driveRxSeen = rx.rxCount;
          driveStateOnCommand(driveState, rx.speedRps, rx.turnDps, rx.rxMs);
        }
        drive = driveStateStep(driveState, millis(), safetyOut.allow);
      }

      int16_t cmd = 0;  // 보드에 쓸 값(+ = 뒤). 앞으로 굴리려면 음수
      if (safetyOut.allow && hasRate) {
        // 속도 루프(SCRUM-367)가 만든 보정 각도를 목표에 더해 안쪽 각도 PID에 넘긴다.
        // vkp=vki=0(기본값)이면 tiltOffsetDeg도 0이라 기존 SCRUM-365 동작과 같다.
        PidParams effectivePid = pid;
        effectivePid.targetDeg = pid.targetDeg + tiltOffsetDeg;
        const AnglePidOutput pidOut = anglePidStep(pidState, effectivePid, filterDeg,
                                                   rateDegPerSec, pidDtSec, bala::kMotorLimit);
        cmd = anglePidToMotorBoardCmd(pidOut.forwardCmd);
      } else {
        anglePidReset(pidState);
        speedLoopReset(speedLoopState);
        tiltOffsetDeg = 0.0f;
      }

      ++encoderTicks;
      const bool readEncNow = (encoderTicks >= kEncoderDivisor);
      if (readEncNow) encoderTicks = 0;

      I2cGuard guard;
      if (guard.locked()) {
        // TODO(SCRUM-442): 조종 목표 회전(drive.turnDps, deg/s, 왼쪽 = +)으로 좌우 바퀴 차이를 만든다.
        motorOk = bala::setMotorSpeed(cmd, cmd, &motorL, &motorR);
        if (!motorOk) {
          motorL = 0;  // 쓰기에 실패하면 보드가 무엇을 받았는지 모른다. 표시는 0으로 둔다
          motorR = 0;
        }
        if (readEncNow) {
          int32_t l = 0;
          int32_t r = 0;
          if (bala::readEncoders(l, r)) {
            encL = l;
            encR = r;
            // 실패한 차례는 lastEncUs를 건드리지 않아, 다음 성공 때 실제 간격으로 계산된다.
            const float encDtSec =
                hasLastEnc ? static_cast<float>(nowUs - lastEncUs) / 1000000.0f : 0.0f;
            lastEncUs = nowUs;
            hasLastEnc = true;
            const WheelSpeedOutput ws = wheelSpeedStep(wheelSpeedState, encL, encR, encDtSec);
            wheelSpeedRawCps = ws.valid ? ws.rawAvgCps : 0.0f;
            wheelSpeedCps = ws.filteredCps;
            // 속도 루프는 엔코더 읽기가 성공한 50Hz 차례에만 한 스텝 적분한다(SCRUM-367).
            if (safetyOut.allow && ws.valid) {
              // TODO(SCRUM-440): 조종 목표 앞뒤 속도(drive.speedRps, rev/s, 앞 = +)를 속도 루프
              // 목표로 넣는다(지금은 목표 0 = 제자리 유지).
              const SpeedLoopOutput sl =
                  speedLoopStep(speedLoopState, pid.vkp, pid.vki, wheelSpeedCps, encDtSec);
              tiltOffsetDeg = sl.tiltOffsetDeg;
            } else if (!safetyOut.allow) {
              // 정지 중 바퀴가 굴러도 재개 시 적분이 튀지 않게 매번 지운다.
              speedLoopReset(speedLoopState);
              tiltOffsetDeg = 0.0f;
            }
          }
        }
      } else {
        motorOk = false;
      }
    }

    ControlSnapshot snap = {++seq,     s,      tiltDeg, gyroDeg, filterDeg,      motorOk,
                            calSource, motorL, motorR,  encL,    encR,
                            safetyOut.allow, safetyOut.reason, wheelSpeedRawCps, wheelSpeedCps,
                            tiltOffsetDeg, drive.speedRps, drive.turnDps, drive.reason};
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
      ts.drvV = drive.speedRps;
      ts.drvW = drive.turnDps;
      telemetryQueuePush(ts);
    }
  }
}

// 화면/관리 태스크: Core 0 고정, 20ms. 버튼·배터리·시리얼·화면·지터 요약을 맡는다.
void uiTask(void*) {
  bool screenOn = true;
  bool wiredOn = false;  // B 버튼 유선 모드. RAM에만 두고 저장하지 않는다.
  BalanceToggleState balanceToggle;
  balanceToggleInit(balanceToggle);
  // 비상 정지(SCRUM-362). 화면 태스크가 낸 요청 기준의 래치 상태(게이트와 같은 순서로 바뀐다).
  bool estopLatched = false;
  bool cClearArmed = false;  // 지금 C 누름이 래치가 걸린 뒤에 시작됐는가(그 클릭만 해제로 센다)
  bool cHoldNetArmed = false;  // 지금 C 누름을 길게 하면 네트워크를 토글하는가(비상 정지를 건 누름은 아님)
  const ControlSnapshot initCtl = sharedReadControl();
  SafetyReason lastSafetyReason = initCtl.safetyReason;
  // 제어 루프 감시(SCRUM-362)
  uint32_t lastSeq = initCtl.seq;
  uint32_t lastSeqChange = millis();
  bool controlStalled = false;
  uint32_t lastStallStop = 0;
  int batteryLevel = initBatteryLevel;
  UsbPowerState usbPower = initUsbPower;
  uint32_t lastStatus = 0;
  uint32_t lastUi = 0;
  uint32_t lastBattery = 0;
  uint32_t lastJitter = millis();
  uint32_t lastJitterMaxUs = 0;
  uint32_t lastNetPrint = millis();
  char serialPidLine[kSerialPidLineBufSize] = {0};
  size_t serialPidLen = 0;
  bool serialPidOverflow = false;
  Mode publishedMode = decideMode(wiredOn, usbPower);
  int publishedBattery = batteryLevel;
  sharedPublishUiMeta({publishedMode, publishedBattery, 0});

  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(kUiTaskPeriodMs));

    M5.update();
    const uint32_t now = millis();
    const ControlSnapshot ctl = sharedReadControl();
    pollSerialPidCommand(serialPidLine, serialPidLen, serialPidOverflow);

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

    if (M5.BtnB.wasPressed()) {
      wiredOn = !wiredOn;
      Serial.printf("wired: %s\n", wiredOn ? "on" : "off");
    }

    const Mode mode = decideMode(wiredOn, usbPower);

    // 비상 정지·밸런싱 토글(SCRUM-362/SCRUM-365).
    // C 누름이 시작될 때 이미 래치가 걸려 있었는지 기억한다. 비상 정지를 건 바로 그 C 누름의
    // 떼기 클릭으로는 풀리지 않게 하기 위해서다.
    if (M5.BtnC.wasPressed()) {
      cClearArmed = estopLatched;
      cHoldNetArmed = true;
    }
    const bool motorRunning = ctl.safetyAllow || ctl.motorL != 0 || ctl.motorR != 0;
    const BalanceToggleInput toggleIn = {
        mode,
        ctl.safetyReason,
        motorRunning,
        estopLatched,
        M5.BtnA.wasPressed(),
        M5.BtnA.wasClicked(),
        M5.BtnA.wasHold(),
        M5.BtnB.wasPressed(),
        M5.BtnC.wasPressed(),
    };
    const BalanceToggleOutput toggleOut = balanceToggleStep(balanceToggle, toggleIn);
    if (toggleOut.triggerEstop) {
      estopLatched = true;
      sharedRequestEstop();
      if (M5.BtnC.wasPressed()) cHoldNetArmed = false;  // 비상 정지를 건 C를 오래 눌러도 네트워크는 그대로
      Serial.printf("safety: estop request btn=%s\n",
                    M5.BtnA.wasPressed() ? "A" : (M5.BtnB.wasPressed() ? "B" : "C"));
    }
    if (M5.BtnC.wasClicked() && estopLatched && cClearArmed) {
      estopLatched = false;
      cClearArmed = false;
      sharedRequestEstopClear();
      Serial.println("safety: estop clear request");
    }
    // C 길게: 네트워크 켜기/끄기. 1초를 넘는 순간 한 번 토글하고, 그 뒤 떼는 것은 클릭이 아니다.
    if (M5.BtnC.wasHold() && cHoldNetArmed) {
      cClearArmed = false;
      cHoldNetArmed = false;
      const bool nextOn = netToggleEnabled();
      Serial.printf("net: toggle %s\n", nextOn ? "on" : "off");
      if (nextOn && !netGetStatus().configured) {
        Serial.println("net: not configured (wifi_secrets.h)");
      }
    }

    // 게이트 이유가 바뀌면 시리얼에 한 줄 남긴다.
    if (ctl.safetyReason != lastSafetyReason) {
      printSafetyTransition(lastSafetyReason, ctl.safetyReason, ctl.filterDeg);
      lastSafetyReason = ctl.safetyReason;
    }

    // 제어 루프 감시: seq가 100ms 넘게 그대로면 제어 태스크가 멈춘 것으로 보고
    // I2C 잠금을 잡아 직접 모터를 멈춘다(멈춰 있는 동안 200ms마다). 살아 있으면 아무것도 하지 않는다.
    if (ctl.seq != lastSeq) {
      lastSeq = ctl.seq;
      lastSeqChange = now;
      if (controlStalled) {
        controlStalled = false;
        Serial.println("safety: control resumed");
      }
    } else if (now - lastSeqChange > kControlStallMs) {
      if (!controlStalled) {
        controlStalled = true;
        lastStallStop = now - kStallStopIntervalMs;  // 바로 한 번 멈춘다
        Serial.println("safety: control stall");
      }
      if (now - lastStallStop >= kStallStopIntervalMs) {
        lastStallStop = now;
        I2cGuard guard;
        if (guard.locked()) {
          bala::stopMotors();
        }
      }
    }

    // A: 정지 중 짧게 클릭=화면 켜기/끄기, NORMAL 안전 대기에서 길게(0.5초)=밸런싱 ON(토글 유지).
    // 토글이 켜진 동안에도 20ms마다 100ms 임대(lease) 기한을 갱신해 uiTask가 멈추면 자동 정지한다.
    if (toggleOut.toggleScreen) {
      screenOn = !screenOn;
      uiSetScreenOn(screenOn);
    }
    if (toggleOut.enabled) {
      uint32_t until = now + kMotorTestLeaseMs;
      if (until == 0) until = 1;  // 0은 "요청 없음"이라 피한다
      sharedSetMotorTestUntil(until);
    } else {
      sharedSetMotorTestUntil(0);
    }
    if (toggleOut.stateChanged) {
      Serial.printf("balance: %s\n", toggleOut.enabled ? "on" : "off");
    }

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
      state.safetyReason = snap.safetyReason;
      state.controlStalled = controlStalled;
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
      // rx_drv·rx_drv_inv·ip는 SCRUM-438 조종 명령 수신 카운터와 로컬 IP(연결 전 "-")다. 끝에만 덧붙인다.
      Serial.printf(
          "net: enabled=%d state=%s rssi=%d tx_pkt=%lu drop=%lu q=%u rx_cmd=%lu rx_inv=%lu "
          "rx_drv=%lu rx_drv_inv=%lu ip=%s\n",
          ns.enabled ? 1 : 0, netStateName(ns.state), ns.rssi, (unsigned long)ns.txPackets,
          (unsigned long)ns.dropSamples, (unsigned)ns.queueDepth, (unsigned long)ns.rxCmds,
          (unsigned long)ns.rxCmdInvalid, (unsigned long)ns.rxDrive,
          (unsigned long)ns.rxDriveInvalid, ns.ip);
    }
  }
}

}  // namespace

void setup() {
  auto cfg = M5.config();
  M5.begin(cfg);
  bala::stopMotors();  // 가장 먼저 멈춘다
  M5.BtnA.setHoldThresh(kMotorTestHoldMs);  // A 길게(0.5초) = 밸런싱 ON(SCRUM-365)
  M5.BtnC.setHoldThresh(kNetToggleHoldMs);  // C 길게 = 네트워크 토글(SCRUM-362)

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
  const PidLoadSource pidSrc = pidServiceInit();
  const PidParams initPid = sharedReadPidParams();
  Serial.printf(
      "pid: kp=%.4f ki=%.4f kd=%.4f target_deg=%.4f vkp=%.4f vki=%.4f source=%s\n", initPid.kp,
      initPid.ki, initPid.kd, initPid.targetDeg, initPid.vkp, initPid.vki,
      pidSrc == PidLoadSource::Stored ? "nvs" : "default");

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
