#include "pid_service.h"

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

#include "pid_store.h"
#include "shared_state.h"

namespace {

constexpr uint32_t kMutexTimeoutMs = 500;

SemaphoreHandle_t pidMutex = nullptr;
PidParams currentParams = pidParamsDefault();

}  // namespace

PidLoadSource pidServiceInit() {
  if (pidMutex == nullptr) {
    pidMutex = xSemaphoreCreateMutex();
  }

  PidParams loaded = pidParamsDefault();
  if (loadPidParams(loaded)) {
    currentParams = loaded;
    sharedPublishPidParams(currentParams);
    return PidLoadSource::Stored;
  }

  currentParams = pidParamsDefault();
  sharedPublishPidParams(currentParams);
  return PidLoadSource::Default;
}

PidExecResult pidServiceExecute(PidOp op, const PidPatch& patch) {
  if (pidMutex == nullptr ||
      xSemaphoreTake(pidMutex, pdMS_TO_TICKS(kMutexTimeoutMs)) != pdTRUE) {
    return {false, PidError::NvsError, sharedReadPidParams()};
  }

  PidExecResult res = {true, PidError::None, currentParams};

  switch (op) {
    case PidOp::Get:
      res = {true, PidError::None, currentParams};
      break;

    case PidOp::Set: {
      const PidError err = pidParamsApplyPatch(currentParams, patch);
      if (err == PidError::None) {
        sharedPublishPidParams(currentParams);
        res = {true, PidError::None, currentParams};
      } else {
        res = {false, err, currentParams};
      }
      break;
    }

    case PidOp::Reset:
      pidParamsReset(currentParams);
      sharedPublishPidParams(currentParams);
      res = {true, PidError::None, currentParams};
      break;

    case PidOp::Save: {
      // ESP32 NVS 커밋은 양쪽 코어의 플래시 캐시를 수 ms 멈출 수 있으므로
      // 모터가 도는 중에는 저장을 절대 허용하지 않는다.
      const ControlSnapshot ctl = sharedReadControl();
      if (ctl.safetyAllow || ctl.motorL != 0 || ctl.motorR != 0) {
        res = {false, PidError::MotorsRunning, currentParams};
      } else if (!savePidParams(currentParams)) {
        res = {false, PidError::NvsError, currentParams};
      } else {
        currentParams.persisted = true;
        sharedPublishPidParams(currentParams);
        res = {true, PidError::None, currentParams};
      }
      break;
    }
  }

  xSemaphoreGive(pidMutex);
  return res;
}
