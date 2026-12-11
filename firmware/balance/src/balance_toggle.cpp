#include "balance_toggle.h"

void balanceToggleInit(BalanceToggleState& st) {
  st.enabled = false;
  st.aClickScreenArmed = false;
  st.aHoldBalanceArmed = false;
}

BalanceToggleOutput balanceToggleStep(BalanceToggleState& st, const BalanceToggleInput& in) {
  const bool prevEnabled = st.enabled;
  bool triggerEstop = false;
  bool toggleScreen = false;

  // A 누름 시작: 모터가 돌고 있거나 비상 정지 래치가 걸려 있으면
  // 이번 A 누름으로 화면 토글이나 밸런싱 시작을 무장하지 않는다.
  if (in.aPressed) {
    if (in.motorRunning || in.estopLatched) {
      st.aClickScreenArmed = false;
      st.aHoldBalanceArmed = false;
    } else {
      st.aClickScreenArmed = true;
      st.aHoldBalanceArmed = true;
    }
  }

  // 비상 정지 판단: 모터가 도는 중(래치 전) A·B·C 아무 버튼이나 누르면 비상 정지.
  const bool anyBtn = in.aPressed || in.bPressed || in.cPressed;
  if (in.motorRunning && !in.estopLatched && anyBtn) {
    triggerEstop = true;
    st.enabled = false;
    st.aClickScreenArmed = false;
    st.aHoldBalanceArmed = false;
  }

  // 비안전·래치·모드 차단 시 토글 자동 해제(복귀 후 자동 재기동 방지).
  const bool effectiveEstop = in.estopLatched || triggerEstop;
  const bool safeReady =
      motorsAllowed(in.mode) && (in.safetyReason == SafetyReason::None) && !effectiveEstop;
  if (!safeReady) {
    st.enabled = false;
  }

  // A 길게(0.5초): 안전 대기 상태에서만 밸런싱 ON.
  if (in.aHold && st.aHoldBalanceArmed) {
    st.aHoldBalanceArmed = false;
    st.aClickScreenArmed = false;
    if (safeReady && !st.enabled) {
      st.enabled = true;
    }
  }

  // A 짧게 클릭: 무장된 정지 상태 누름만 화면 토글.
  if (in.aClicked && st.aClickScreenArmed) {
    st.aClickScreenArmed = false;
    toggleScreen = true;
  }

  return BalanceToggleOutput{st.enabled, triggerEstop, toggleScreen, st.enabled != prevEnabled};
}
