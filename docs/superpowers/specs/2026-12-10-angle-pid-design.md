# 각도 PID 제어기 설계 (SCRUM-364)

- **작성일:** 2026-12-10
- **Jira:** `SCRUM-364` (상위 `SCRUM-344` 모터 제어와 각도 PID 만들기 / 에픽 `SCRUM-339`)
- **역할 합의:** 원래 사용자 담당 일감이나, 사용자 요청(`1: C`)에 따라 설계 합의 후 AI가 구현·검증을 맡고 사용자는 개념 이해와 실기 튜닝(`SCRUM-365`)을 주도한다.

---

## 1. 목적과 범위

### 목적
- `controlTask`(Core 1, 200Hz)에서 상보 필터 각도(`filterDeg`), 자이로 각속도(`rateDegPerSec`), 실시간 PID 계수(`PidParams`)를 받아 모터 출력을 계산한다.
- 기존 고정 방향 시험 출력(`kMotorTestSpeed = 150`)을 각도 PID 출력으로 교체해, 손으로 잡고 계수를 바꾸며 바퀴 반응을 보는 `SCRUM-365` 단계로 바로 넘어갈 수 있게 한다.

### 목표 (Goals)
1. **순수 C++ PID 모듈 (`angle_pid.{h,cpp}`):** Arduino·M5·FreeRTOS 의존성 없이 분리해 PC 단위 테스트(`pio test -e native`)로 부호·클램프·안티와인드업·리셋·NaN 방어를 검증한다.
2. **제어 내부 부호 통일 (`앞 = +`):** 제어기 내부는 `앞 = +`, `뒤 = -`로 계산하고, 모터 보드 I2C 쓰기 직전에만 하드웨어 규약(`+ = 뒤`, `- = 앞`)에 맞춰 부호를 반전한다.
3. **안전 게이트·데드맨 유지:** 기존 A 버튼 길게(0.5초) 데드맨과 `motor_safety` 게이트를 그대로 유지한다. `allow == false`이면 항상 PID 적분 상태를 리셋하고 모터에 `0`을 쓴다.
4. **200Hz 제어 출력 및 지터 실측:** `safetyStep`·PID 계산·`bala::setMotorSpeed`를 200Hz(5ms)로 실행하고, 실기 `jitter:` 출력으로 주기 밀림이 없는지 검증한다(밀리면 `kMotorCmdDivisor`를 `2`(100Hz)로 조정).

### 비목표 (Non-Goals)
- 속도/위치 외부 루프(`SCRUM-366`, `SCRUM-367`), 혼자 서기 튜닝(`SCRUM-368`), 데드맨 없는 상시 밸런싱 전환, `bala::kMotorLimit`(200) 상향, 대시보드/프로토콜 스키마 변경.

### 금지 사항 (Anti-Goals)
- 안전 게이트(`motor_safety`) 우회, USB 연결 중 모터 허용(`SCRUM-372`/`370`), 부호 반전 실수로 인한 정귀환(기운 반대쪽으로 밀어 더 넘어뜨리는 동작), 정지 중 적분 누적 후 재시작 시 급발진.

---

## 2. 검토한 접근법과 선택

| 접근법 | 내용 | 장단점 | 선택 |
|---|---|---|---|
| **방식 1: 순수 C++ `angle_pid` + 200Hz 출력** | PID·안전 게이트·모터 쓰기를 200Hz(매 틱)로 실행하고 엔코더 읽기만 기존 50Hz 유지 | 5ms 응답으로 진동·위상 지연 최소화, 트립 반응도 4배 빨라짐. I2C 모터 쓰기(4B, ~150µs) 증가분은 지터 실측으로 확인 필요 | **채택 (사용자 선택)** |
| 방식 2: 순수 C++ `angle_pid` + 50Hz 유지 | 기존 `kMotorDivisor = 4`(20ms) 주기 그대로 유지하고 출력만 PID로 교체 | I2C 부하 변화 없음. 다만 20ms 지연으로 `SCRUM-365` 손 튜닝 때 D항 반응이 거칠어짐 | 미채택 |

- **활성화 정책:** 사용자 선택 **1안(데드맨 유지)** — NORMAL 모드에서 A 버튼을 0.5초 이상 누르고 있는 동안만 PID가 모터를 구동하고, 손을 떼면 즉시 정지 및 적분 리셋.

---

## 3. 상세 설계

### 3.1 부호 규약 (실측 근거)
- `filterDeg`: 앞으로 기울면 `+`, 뒤로 기울면 `-` (`main.cpp` 실측).
- `rateDegPerSec = -(s.gx - gyroOffset.x)`: 앞으로 기울어지는 중 `+`, 뒤로 기울어지는 중 `-` (`main.cpp` 실측).
- `bala::setMotorSpeed(l, r)`: `+`가 **뒤**, `-`가 **앞** (`SCRUM-361` 실측, `bala_motor.h`).
- **제어기 내부 규약 (`앞 = +`):**
  - `error = filterDeg - pid.targetDeg`
  - 앞으로 `+5°` 기울면 `error = +5°` → 바퀴가 **앞(`+`)** 으로 굴러 몸통 아래를 받쳐야 한다.
  - 모터 보드 쓰기 직전에 `rawMotorCmd = -out.forwardCmd`로 반전해 `bala::setMotorSpeed(rawMotorCmd, rawMotorCmd, &motorL, &motorR)`를 호출한다.
  - `motorL`, `motorR` 스냅샷·시리얼·텔레메트리 값은 기존과 동일하게 **보드에 실제로 보낸 원시값**을 유지해 대시보드/로그 호환성을 지킨다.

### 3.2 PID 수식 및 안티와인드업 (`angle_pid.{h,cpp}`)
- **입력:** `PidParams`(kp, ki, kd, targetDeg), `filterDeg`, `rateDegPerSec`, `dtSec`, `outputLimit`(기본 `bala::kMotorLimit = 200`).
- **비정상 입력 방어:** `filterDeg`, `rateDegPerSec`, `dtSec`, `kp/ki/kd/targetDeg` 중 하나라도 유한하지 않거나 `dtSec <= 0` 또는 `outputLimit <= 0`이면 상태를 건드리지 않고 출력 `0`을 반환한다(호출부에서 `!allow`와 함께 리셋).
- **각 항 계산:**
  - **P항:** `p = kp * error`
  - **D항 (측정값 미분, 자이로 직접 사용):** `d = kd * rateDegPerSec`
    - 각도 차분 대신 자이로 각속도를 직접 써 노이즈 증폭과 `targetDeg` 변경 시 미분 킥(Derivative Kick)을 없앤다.
  - **I항 + 안티와인드업 (조건부 적분 + 클램프):**
    - `ki <= 0.0f`이면 `state.integral = 0.0f`, `i = 0.0f` (튜닝 중 `ki=0`으로 내렸을 때 잔여 적분 제거).
    - `ki > 0.0f`이면:
      - 먼저 기존 적분으로 시험 출력 `preTotal = p + ki * state.integral + d`를 본다.
      - 이미 `preTotal >= outputLimit && error > 0`이거나 `preTotal <= -outputLimit && error < 0`이면(출력 포화 상태에서 포화를 더 키우는 방향) 이번 틱 적분을 건너뛴다.
      - 그렇지 않으면 `state.integral += error * dtSec`를 더하고, `|ki * state.integral| <= outputLimit` 범위(`[-outputLimit / ki, +outputLimit / ki]`)로 클램프한다.
      - `i = ki * state.integral`.
  - **최종 출력:**
    - `total = clamp(p + i + d, -outputLimit, +outputLimit)`
    - `forwardCmd = clampMotor(lroundf(total), outputLimit)` (`int16_t`, `앞 = +`).
- **상태 리셋 (`anglePidReset(AnglePidState&)`):**
  - `state.integral = 0.0f`.
  - `safetyOut.allow == false`인 매 틱마다 호출해 정지·래치·데드맨 해제 시 적분값을 완전히 비운다.

### 3.3 `controlTask` 통합 및 주기 구성 (`main.cpp`)
- `kControlPeriodMs = 5` (200Hz), `kMotorCmdDivisor = 1` (200Hz; 실측 지터 초과 시 `2`=100Hz로 조정 가능하도록 상수 분리), `kEncoderDivisor = 4` (50Hz 유지).
- 자이로가 아직 시작되지 않은 첫 틱(`!hasRate`)에는 `rateDegPerSec = 0.0f`, `dtSec = 0.0f`로 두어 PID 출력이 `0`이 되게 한다.
- 매 `kMotorCmdDivisor` 틱마다:
  1. `safetyStep(safety, in)` 실행.
  2. `safetyOut.allow`가 `true`이면 `anglePidStep(pidState, pid, filterDeg, rateDegPerSec, dtSec, bala::kMotorLimit)` 계산 → `rawCmd = -out.forwardCmd`.
  3. `safetyOut.allow`가 `false`이면 `anglePidReset(pidState)` → `rawCmd = 0`.
  4. `I2cGuard` 안에서 `bala::setMotorSpeed(rawCmd, rawCmd, &motorL, &motorR)` 호출.
  5. `kEncoderDivisor` 차례일 때 같은 `I2cGuard` 안에서 `bala::readEncoders` 호출.
- `kp = ki = kd = 0`(현재 NVS 기본값) 상태에서는 `allow == true`여도 `rawCmd = 0`이므로 안전하다.

### 3.4 검증 계획
1. **PC 단위 테스트 (`pio test -d firmware/balance -e native`):**
   - `test_angle_pid`: P/I/D 개별 항 부호(앞 기움 `+`, 복귀 중 D 브레이크), `targetDeg` 오프셋, 출력 클램프(`±200`), 안티와인드업(포화 시 적분 정지 + `|ki*integral| <= limit`), `ki=0` 시 적분 초기화, `anglePidReset()`, NaN/`dt<=0` 방어, 모터 보드 부호 반전 헬퍼 검증.
2. **펌웨어 빌드 (`pio run -d firmware/balance`):** 기존 경고/에러 없이 컴파일 및 링크 통과.
3. **실기 검증 (COM4 + 배터리 NORMAL 모드):**
   - 유선(COM4)에서 `jitter:` `over=0` 및 `max_us` 확인(200Hz 모터 I2C 쓰기가 제어 주기를 밀지 않는지 실측).
   - 기본값(`0,0,0,0`)에서 A 길게 눌러도 모터 0 유지 확인.
   - 소규모 P값(예: `kp=5`, `ki=0`, `kd=0`)으로 설정 후 배터리 NORMAL 모드에서 손으로 잡고 앞/뒤로 살짝 기울이며 A 길게 눌렀을 때 **기울어진 방향(앞으로 기울면 바퀴가 앞)** 으로 도는지 확인, A 떼면 즉시 정지 확인.

---

## 4. 구현자에게 맡기는 사항
- `AnglePidState`, `AnglePidOutput`의 세부 필드 명칭과 `angle_pid.{h,cpp}` 내부 헬퍼 구조.
- `main.cpp` 내 `controlTask` 주석·상수 이름 정리(기존 `SCRUM-361` 방향 시험 상수 `kMotorTestSpeed` 제거 여부 포함).
