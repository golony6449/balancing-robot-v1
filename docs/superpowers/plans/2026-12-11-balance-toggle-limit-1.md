# 밸런싱 토글 및 모터 출력 상한 600 전환 계획 (SCRUM-365)

**Goal:** `SCRUM-365` 바닥 밸런싱 튜닝을 위해 `bala::kMotorLimit`을 `200 → 600`으로 올리고, A 버튼 길게(0.5초)를 데드맨에서 밸런싱 토글(ON 유지, A·B·C 아무 버튼 비상 정지, 래치·모드 변경 시 자동 해제)로 전환한다.

## Global Constraints

- 기존 `motor_safety.{h,cpp}`, `mode.{h,cpp}`, `angle_pid.{h,cpp}`, `pid_service.{h,cpp}`의 안전 규칙(USB 연결 중 모터 차단, 40° 기울기 래치, 비상 정지 래치, `!allow` 시 적분 리셋)을 변경하거나 우회하지 않는다.
- `balance_toggle.{h,cpp}`는 Arduino·M5·FreeRTOS 의존성 없는 순수 C++로 작성해 `pio test -e native`(Unity)로 검증한다.
- 시리얼 상태 줄(`printStatus`) 키/순서 및 UDP 텔레메트리 포맷을 변경하지 않는다.
- `firmware/balance/src/wifi_secrets.h`는 절대 읽거나 만들지 않는다.

## Review Focus

1. **A 버튼 비상 정지와 화면/토글 오동작 방지:** 모터가 도는 중 A를 누르면 즉시 비상 정지(`triggerEstop = true`) 및 `enabled = false`가 되며, 그 A 누름을 떼거나(클릭) 길게 눌러도 화면이 꺼지거나 밸런싱이 다시 켜지지 않아야 한다.
2. **안전 차단·모드 변경 시 토글 자동 해제:** 기울기 래치(`Tilt`), 센서 래치(`Sensor`), 비상 정지(`EStop`), USB 연결(`Mode`), 재무장(`Rearm`) 중 어느 하나라도 발생하면 `enabled`가 즉시 `false`로 내려가, USB를 꽂았다 뽑거나 로봇을 다시 세워도 저절로 모터가 돌지 않아야 한다.
3. **안전 대기 상태에서만 토글 시작:** `motorsAllowed(mode) && safetyReason == SafetyReason::None && !estopLatched`일 때만 A 길게(0.5초)로 `enabled = true`가 된다.
4. **워치독/임대(lease) 유지:** `enabled == true`인 동안에도 `uiTask`가 매 20ms마다 `sharedSetMotorTestUntil(now + kMotorTestLeaseMs)`를 갱신해, `uiTask`가 멈추면 100ms 안에 `controlTask`가 스스로 정지한다.
5. **모터 출력 상한 600:** `bala::kMotorLimit = 600`이며, 기존 `test_motor_safety`·`test_angle_pid` 등 모든 단위 테스트가 통과한다.

---

### 작업 1: 순수 C++ `balance_toggle` 상태 머신, 모터 상한 600, `main.cpp` 통합

**Files:**
- Create: `firmware/balance/src/balance_toggle.h`
- Create: `firmware/balance/src/balance_toggle.cpp`
- Create: `firmware/balance/test/test_balance_toggle/test_main.cpp`
- Modify: `firmware/balance/platformio.ini`
- Modify: `firmware/balance/src/bala_motor.h`
- Modify: `firmware/balance/src/main.cpp`
- Modify: `CLAUDE.md`

**Interfaces (`firmware/balance/src/balance_toggle.h`):**
- `struct BalanceToggleState { bool enabled; bool aClickScreenArmed; bool aHoldBalanceArmed; };`
- `struct BalanceToggleInput { Mode mode; SafetyReason safetyReason; bool motorRunning; bool estopLatched; bool aPressed; bool aClicked; bool aHold; bool bPressed; bool cPressed; };`
- `struct BalanceToggleOutput { bool enabled; bool triggerEstop; bool toggleScreen; bool stateChanged; };`
- `void balanceToggleInit(BalanceToggleState& st);`
- `BalanceToggleOutput balanceToggleStep(BalanceToggleState& st, const BalanceToggleInput& in);`
