#pragma once
#include <stddef.h>
#include <stdint.h>

// 원격 조종 명령 통로 #drv1(SCRUM-438): 서명·세션 검증 파서, 순번 추적기, 목표 상태(데드맨·상한·중립 재무장).
// Arduino·M5·FreeRTOS에 기대지 않는 순수 C++ 모듈. 실행 테스트: pio test -e native
//
// 형식: #drv1,<device_id>,<boot_id>,<seq>,<v_rps>,<w_dps>,hmac256:<64 소문자 hex>\n
// 부호: v_rps 앞 = +, w_dps 왼쪽(위에서 봤을 때 반시계) = +.
// 조종 목표는 모터 안전 게이트(motor_safety)를 열거나 우회하지 못한다. 게이트가 막히면 목표도 0이다.

constexpr size_t kDriveMaxPacketBytes = 128;
constexpr float kDriveMaxSpeedRps = 0.3f;   // 앞뒤 목표 상한(rev/s)
constexpr float kDriveMaxTurnDps = 90.0f;   // 회전 목표 상한(deg/s)
constexpr uint32_t kDriveLeaseMs = 300;     // 데드맨: 마지막 명령 뒤 이 시간이 넘으면 목표 0

enum class DriveParseResult { Ok, Ignored, BadAuth, BadSession, InvalidFormat, InvalidParam };

struct DriveCommand {
  uint32_t seq;
  float speedRps;  // 앞 = +, 아직 자르지 않은 값(유한)
  float turnDps;   // 왼쪽 = +
};

// #drv1 패킷을 검증·파싱한다. 검사 순서는 #cmd1과 같다:
// 길이 → 접두사 → 제어문자 → 키 비었는지(fail-closed) → 필드 수·빈 필드 → HMAC → 세션 → seq → 값.
// Ok가 아니면 out은 0으로 채운다. 범위를 넘는 값은 거부하지 않는다(자르기는 목표 상태가 한다).
DriveParseResult driveParseVerifiedCommand(const char* raw, size_t rawLen,
                                           const char* expectedDeviceId,
                                           const char* expectedBootId, const char* hmacKey,
                                           DriveCommand& out);

// 순번 추적: 지금까지 받은 최대값보다 클 때만 true를 돌려주고 갱신한다(0은 항상 거부).
struct DriveSeqTracker {
  uint32_t lastSeq;
};
void driveSeqTrackerInit(DriveSeqTracker& t);
bool driveSeqTrackerAccept(DriveSeqTracker& t, uint32_t seq);

// 목표 상태(제어 태스크가 소유). 판단 순서: 게이트 → 재무장 → 데드맨 → 활성.
enum class DriveReason { Idle, Active, Lease, Gate, Rearm };

struct DriveState {
  float speedRps;    // 자른 값
  float turnDps;
  uint32_t rxMs;     // 마지막 명령을 받은 millis
  bool hasCmd;       // 받은 명령이 하나라도 있는가
  bool needNeutral;  // 게이트가 막힌 뒤(또는 부팅 직후) 0 명령을 받아야 다시 움직인다
};

struct DriveOutput {
  float speedRps;  // 제어에 넘길 목표(막히면 0)
  float turnDps;
  DriveReason reason;
};

void driveStateInit(DriveState& s);  // needNeutral = true로 시작한다
// 명령을 받았을 때 부른다. 유한하지 않은 값은 0으로 보고, 상한으로 자른다.
// 자른 결과가 (0, 0)이면 중립으로 보고 재무장을 푼다.
void driveStateOnCommand(DriveState& s, float speedRps, float turnDps, uint32_t rxMs);
// 모터 명령 차례마다 부른다. gateAllow는 그 차례의 안전 게이트 판단(safetyOut.allow)이다.
DriveOutput driveStateStep(DriveState& s, uint32_t nowMs, bool gateAllow);

// 시리얼 상태 줄의 drv=<이름>: idle·active·lease·gate·rearm
const char* driveReasonName(DriveReason reason);
