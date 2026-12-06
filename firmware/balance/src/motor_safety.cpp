#include "motor_safety.h"

#include <cmath>

void safetyInit(SafetyState& st, uint32_t estopCount, uint32_t estopClearCount) {
  st.tiltLatched = false;
  st.sensorLatched = false;
  st.estopLatched = false;
  st.armed = false;
  st.lastEstopCount = estopCount;
  st.lastEstopClearCount = estopClearCount;
}

SafetyOutput safetyStep(SafetyState& st, const SafetyInput& in) {
  // 1) 비상 정지: 카운터가 늘었으면 새 요청이다. 같은 걸음에 둘 다 늘었으면
  //    화면 태스크는 "래치가 걸린 뒤에 시작된 해제 누름"만 세므로 걸기 → 풀기 순으로 처리한다.
  if (in.estopCount != st.lastEstopCount) {
    st.lastEstopCount = in.estopCount;
    st.estopLatched = true;
    st.armed = false;
  }
  if (in.estopClearCount != st.lastEstopClearCount) {
    st.lastEstopClearCount = in.estopClearCount;
    st.estopLatched = false;  // 걸려 있지 않을 때의 해제 요청은 아무 일도 하지 않는다
  }

  // 2) 센서: 모르면 멈춘다(fail-safe).
  const bool sensorValid = in.imuOk && !std::isnan(in.filterDeg);
  if (!sensorValid) {
    st.sensorLatched = true;
    st.armed = false;
  }

  // 3) 기울기 래치: |각도| > 40°면 걸린다. 센서 값이 유효할 때만 본다.
  const float absDeg = sensorValid ? std::fabs(in.filterDeg) : 0.0f;
  if (sensorValid && absDeg > kTiltTripDeg) {
    st.tiltLatched = true;
    st.armed = false;
  }

  // 4) 재무장: 센서가 유효하고 10° 안으로 돌아왔고 손을 뗐을 때만 기울기·센서 래치가 풀린다.
  const bool rearmOk = sensorValid && absDeg < kTiltRearmDeg && !in.motorRequested;
  if (rearmOk) {
    st.tiltLatched = false;
    st.sensorLatched = false;
  }

  // 5) 무장: 래치가 하나도 없고 손을 뗀 것을 보면 다시 돌 수 있다.
  const bool anyLatch = st.estopLatched || st.tiltLatched || st.sensorLatched;
  if (!anyLatch && !in.motorRequested) {
    st.armed = true;
  }

  SafetyReason reason = SafetyReason::None;
  if (st.estopLatched) {
    reason = SafetyReason::EStop;
  } else if (st.tiltLatched) {
    reason = SafetyReason::Tilt;
  } else if (st.sensorLatched) {
    reason = SafetyReason::Sensor;
  } else if (!motorsAllowed(in.mode)) {
    reason = SafetyReason::Mode;  // 래치 없음: NORMAL로 돌아오면 바로 허용
  } else if (!st.armed) {
    reason = SafetyReason::Rearm;
  }

  const bool allow = reason == SafetyReason::None && in.motorRequested;
  return SafetyOutput{allow, reason};
}

const char* safetyReasonName(SafetyReason r) {
  switch (r) {
    case SafetyReason::None: return "none";
    case SafetyReason::Mode: return "mode";
    case SafetyReason::Sensor: return "sensor";
    case SafetyReason::Tilt: return "tilt";
    case SafetyReason::EStop: return "estop";
    case SafetyReason::Rearm: return "rearm";
  }
  return "unknown";
}
