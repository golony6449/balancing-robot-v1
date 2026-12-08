#pragma once

#include "pid_params.h"
#include "pid_protocol.h"

// netTask(UDP #cmd1)와 uiTask(시리얼 pid ...)의 PID 계수 변경·NVS 저장을 직렬화하는 서비스(SCRUM-363).

enum class PidLoadSource {
  Default,
  Stored,
};

struct PidExecResult {
  bool ok;
  PidError err;
  PidParams params;
};

// 부팅 시 setup()에서 태스크 생성 전에 1회 호출한다. NVS 로드 후 공유 상태에 게시한다.
PidLoadSource pidServiceInit();

// 뮤텍스로 직렬화해 get/set/save/reset을 실행하고 최신 PidParams를 반환한다.
// save는 모터가 도는 중(safetyAllow || motorL != 0 || motorR != 0)이면 MotorsRunning으로 거부한다.
PidExecResult pidServiceExecute(PidOp op, const PidPatch& patch);
