#pragma once
#include <stddef.h>
#include <stdint.h>

#include "pid_params.h"

// 양방향 UDP PID 제어 프로토콜(#cmd1/#ack1), 단조 순번·멱등 추적기, 시리얼 명령 파서(SCRUM-363).
// 하드웨어·동적 할당에 기대지 않는 순수 C++ 모듈.

constexpr size_t kPidMaxPacketBytes = 512;
constexpr size_t kPidMaxPayloadBytes = 128;

enum class PidOp {
  Get,
  Set,
  Save,
  Reset,
};

struct PidCommand {
  uint32_t cmdSeq;
  PidOp op;
  PidPatch patch;
  char rawPayload[kPidMaxPayloadBytes];
};

enum class PidCmdParseResult {
  Ok,
  Ignored,
  BadAuth,
  BadSession,
  Replay,
  InvalidFormat,
  UnknownOp,
  InvalidParam,
  OutOfRange,
};

struct PidCmdTracker {
  uint32_t lastSeq;
  PidOp lastOp;
  char lastPayload[kPidMaxPayloadBytes];
  bool lastOk;
  PidError lastErr;
};

enum class PidCmdDisposition {
  Execute,
  ReplayAck,
  Drop,
};

void pidCmdTrackerInit(PidCmdTracker& tracker);
PidCmdDisposition pidCmdTrackerCheck(const PidCmdTracker& tracker, uint32_t seq, PidOp op,
                                     const char* rawPayload);
void pidCmdTrackerRecord(PidCmdTracker& tracker, uint32_t seq, PidOp op, const char* rawPayload,
                         bool ok, PidError err);

// #cmd1 패킷의 HMAC-SHA256 서명(fail-closed), 세션(device_id·boot_id), 순번·인자를 검증·파싱한다.
// 서명·세션·cmd_seq > 0을 통과하면 UnknownOp/InvalidParam/OutOfRange 반환 시에도 out.cmdSeq와
// out.rawPayload를 채워 호출 측이 오류 #ack1을 회신할 수 있게 한다.
PidCmdParseResult pidParseVerifiedCommand(const char* raw, size_t rawLen,
                                          const char* expectedDeviceId, const char* expectedBootId,
                                          const char* hmacKey, PidCommand& out);

// 서명된 #ack1 응답 패킷을 조립한다(끝 '\n' 포함).
// hmacKey가 비어 있거나(fail-closed) 버퍼가 부족하면 out[0] = '\0'으로 두고 0을 반환한다.
size_t pidFormatAck(char* out, size_t outSize, const char* deviceId, const char* bootId,
                    uint32_t cmdSeq, bool ok, PidError err, uint32_t tMs, const PidParams& params,
                    const char* hmacKey);

enum class SerialPidParseResult {
  NotPid,
  Ok,
  InvalidSyntax,
  InvalidParam,
  OutOfRange,
};

// 벤치용 시리얼 한 줄(`pid get`, `pid set k=v ...`, `pid save`, `pid reset`)을 파싱한다.
SerialPidParseResult pidParseSerialLine(const char* line, PidOp& opOut, PidPatch& patchOut);
