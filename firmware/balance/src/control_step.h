// 제어 한 틱의 순서(SCRUM-454). 펌웨어(main.cpp)와 PC 시뮬레이터(tools/sim)가 같이 쓴다.
//
// IMU 읽기 → 가속도 각도 → 자이로 적분·상보 필터 → 안전 게이트 → 조종 목표 → 각도 PID
// → (잠금 안에서) 모터 쓰기 → (차례면) 엔코더 읽기 → 바퀴 속도 → 속도 루프.
// 지터 기록·스냅샷 게시·텔레메트리 큐 넣기·주기 대기는 부르는 쪽(main.cpp)이 한다.
//
// 순수 C++이다. Arduino·M5·FreeRTOS·공유 상태·I2C 잠금을 직접 쓰지 않고, 하드웨어 접근은
// ControlHw 콜백으로 받는다. 그래서 PC 단위 테스트(pio test -e native)와 시뮬레이터에서 그대로 빌드된다.
#pragma once

#include <stdint.h>

#include "angle_pid.h"
#include "drive_cmd.h"
#include "gyro_cal.h"
#include "imu_reader.h"
#include "mode.h"
#include "motor_safety.h"
#include "pid_params.h"
#include "speed_loop.h"
#include "wheel_speed.h"

constexpr uint32_t kControlPeriodMs = 5;  // 200Hz
// 200Hz / 1 = 200Hz 안전 게이트·각도 PID·모터 명령 쓰기(SCRUM-364). 실측 지터가 넘치면 2(100Hz)로 조정한다.
constexpr uint32_t kMotorCmdDivisor = 1;
constexpr uint32_t kEncoderDivisor = 4;  // 200Hz / 4 = 50Hz 엔코더 읽기
// 상보 필터 계수: 200Hz에서 시간 상수 τ ≈ 0.99 × 0.005 / 0.01 = 0.495초.
// 100Hz에서 검증한 0.98(τ ≈ 0.49초, SCRUM-352)과 같은 시간 상수다.
constexpr float kFilterAlpha = 0.99f;

// 마지막으로 게시된 조종 명령(#drv1, SCRUM-438). rxCount가 바뀌었을 때만 목표 상태에 넣는다.
struct ControlDriveRx {
  float speedRps;    // 자르기 전 값(유한)
  float turnDps;
  uint32_t rxMs;     // 받은 millis
  uint32_t rxCount;  // 단조 증가 게시 횟수
};

// 틱 바깥에서 오는 값. 펌웨어에서는 main.cpp가 공유 상태에서 읽어 채운다.
struct ControlInput {
  uint32_t nowUs;              // 이번 틱 micros()
  uint32_t nowMs;              // 이번 틱 millis() (데드맨·임대 판단에 같은 값 사용)
  GyroOffset gyroOffset;       // 보정으로 정한 자이로 오프셋(deg/s)
  PidParams pid;               // 이번 틱의 PID 계수 스냅샷
  Mode mode;
  bool motorRequested;         // 밸런싱 임대가 살아 있음(부르는 쪽이 계산)
  uint32_t estopCount;         // 비상 정지 요청 누적 횟수
  uint32_t estopClearCount;    // 비상 정지 해제 요청 누적 횟수
  ControlDriveRx drive;        // 마지막으로 게시된 조종 명령
};

// motorIo 콜백의 결과.
struct MotorIoResult {
  bool locked;           // false면 쓰기·읽기 모두 안 함 → motorOk=false, motorL/R 유지
  bool writeOk;          // false면 motorOk=false, motorL=R=0
  int16_t sentL, sentR;  // 보드에 실제로 보낸 값(±bala::kMotorLimit로 자른 값)
  bool encRead;          // 이번에 엔코더 읽기를 시도해 성공했는지
  int32_t encL, encR;
};

// 하드웨어 콜백. ctx는 구현이 쓰는 포인터.
struct ControlHw {
  void* ctx;
  // 잠금 실패·읽기 실패면 ok=false인 샘플을 돌려준다.
  ImuSample (*readImu)(void* ctx);
  // 잠금 → 모터 쓰기(cmdL, cmdR) → readEncoders면 엔코더 읽기(쓰기 실패와 무관) → 잠금 해제, 순서 고정.
  MotorIoResult (*motorIo)(void* ctx, int32_t cmdL, int32_t cmdR, bool readEncoders);
};

// 제어 태스크가 틱 사이에 들고 가는 상태 전부. controlStateInit()으로 시작한다.
struct ControlState {
  // 각도
  float gyroDeg;       // 자이로만 쌓은 각도(드리프트 비교용)
  float filterDeg;     // 상보 필터 각도. 첫 유효 샘플에서 가속도 각도로 시작한다(그 전엔 NAN)
  bool gyroStarted;
  uint32_t lastGyroUs;
  // 분주
  uint32_t motorCmdTicks;  // 첫 틱에서 바로 한 번 쓴다(정지)
  uint32_t encoderTicks;   // 첫 틱에서 바로 한 번 읽는다
  // 모터·엔코더
  int16_t motorL;
  int16_t motorR;
  bool motorOk;
  int32_t encL;
  int32_t encR;
  // 바퀴 속도(SCRUM-366)
  WheelSpeedState wheelSpeed;
  uint32_t lastEncUs;
  bool hasLastEnc;
  float wheelSpeedRawCps;
  float wheelSpeedCps;
  // 속도·위치 PI(SCRUM-367)
  SpeedLoopState speedLoop;
  float tiltOffsetDeg;
  // 각도 PID(SCRUM-364)
  AnglePidState pid;
  float pidDtAccumSec;  // 모터 명령 차례 사이에 쌓인 dt. 쓸 때마다 0으로 되돌린다
  // 안전 게이트(SCRUM-362)
  SafetyState safety;
  SafetyOutput safetyOut;
  // 조종 목표(SCRUM-438)
  DriveState drive;
  uint32_t driveRxSeen;
  DriveOutput driveOut;
};

// 한 틱의 결과. 펌웨어는 이것으로 스냅샷·텔레메트리를 만든다.
struct ControlOutput {
  ImuSample imu;
  float tiltDeg;     // 가속도 각도
  float gyroDeg;     // 자이로 적분 각도
  float filterDeg;   // 상보 필터 각도
  bool hasRate;      // 이번 틱에 유효한 각속도가 있었는지
  float rateDegPerSec;
  bool motorOk;
  int16_t motorL, motorR;
  int32_t encL, encR;
  SafetyOutput safety;
  float wheelSpeedRawCps, wheelSpeedCps, tiltOffsetDeg;
  DriveOutput drive;
};

// 시작 시점의 비상 정지 카운터와 조종 명령 수신 횟수를 "이미 본 값"으로 두고 시작한다.
void controlStateInit(ControlState& st, uint32_t estopCount, uint32_t estopClearCount,
                      uint32_t driveRxCount);

// 제어 한 틱을 진행한다.
void controlStep(ControlState& st, const ControlInput& in, const ControlHw& hw, ControlOutput& out);
