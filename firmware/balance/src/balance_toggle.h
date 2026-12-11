#pragma once

#include "mode.h"
#include "motor_safety.h"

// 밸런싱 토글 상태 머신(SCRUM-365):
//  - 안전 대기 상태(NORMAL, 안전 게이트 차단 없음, 비상 정지 래치 없음)에서
//    A 길게(0.5초)로 밸런싱을 켠다(토글 ON, 손을 떼도 유지).
//  - 모터가 도는 중 A·B·C 아무 버튼이나 누르면 즉시 비상 정지를 요청하고 토글을 끈다.
//  - 기울기·센서·비상 정지 래치나 모드 차단(USB 연결·유선 모드)이 걸리면 토글을 자동으로 꺼서
//    해제·복귀 뒤에도 저절로 재기동하지 않게 한다.
//  - 정지 상태(비상 정지 래치 아님)에서 A 짧게 클릭은 화면 켜기/끄기.
// Arduino·M5·FreeRTOS 의존성 없는 순수 C++이라 PC 단위 테스트(pio test -e native)로 검증한다.

struct BalanceToggleState {
  bool enabled;
  bool aClickScreenArmed;
  bool aHoldBalanceArmed;
};

struct BalanceToggleInput {
  Mode mode;
  SafetyReason safetyReason;
  bool motorRunning;
  bool estopLatched;
  bool aPressed;
  bool aClicked;
  bool aHold;
  bool bPressed;
  bool cPressed;
};

struct BalanceToggleOutput {
  bool enabled;
  bool triggerEstop;
  bool toggleScreen;
  bool stateChanged;
};

void balanceToggleInit(BalanceToggleState& st);

BalanceToggleOutput balanceToggleStep(BalanceToggleState& st, const BalanceToggleInput& in);
