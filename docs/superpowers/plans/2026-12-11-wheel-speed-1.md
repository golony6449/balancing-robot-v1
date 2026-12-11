# 엔코더 바퀴 속도 계산 (SCRUM-366) 구현 계획 (1회차)

> **For agentic workers:** `junior-selector` 판단 후 주니어(`ds-loop.py`)가 작업 1~2를 순서대로 구현하고 검증한다.

**Goal:** `firmware/balance`에 순수 C++ 엔코더 바퀴 속도 모듈(`wheel_speed.{h,cpp}`)과 Unity PC 단위 테스트를 추가하고, `controlTask` 50Hz 엔코더 읽기 지점에 연결해 `ControlSnapshot` 및 `printStatus` 끝에 `spd_raw=` `spd=`를 출력한다.

**Architecture:** `wheel_speed.{h,cpp}`는 `<stdint.h>`, `<cmath>`만 포함하는 순수 C++로 분리해 `pio test -e native`로 검증한다. `controlTask`는 `bala::readEncoders(l, r)`가 성공한 시점의 `micros()` 경과 시간 `encDtSec`로 `wheelSpeedStep()`을 호출하고, 원시 평균 속도(`rawAvgCps`)와 EMA 필터 속도(`filteredCps`, `α = 0.7`)를 `ControlSnapshot`에 실어 `printStatus` 맨 끝에 출력한다.

**Tech Stack:** C++11/17 (ESP32 Arduino / PlatformIO `bala2fire` + `native` Unity 테스트).

**Spec:** `docs/superpowers/specs/2026-12-11-wheel-speed-design.md`

## Global Constraints

- `wheel_speed.{h,cpp}`는 `<stdint.h>`, `<cmath>` 등 표준 헤더만 포함하며, `<Arduino.h>`, `<M5Unified.h>`, FreeRTOS 헤더를 포함하지 않는다.
- 기존 `motor_safety.{h,cpp}`, `balance_toggle.{h,cpp}`, `angle_pid.{h,cpp}`, `mode.{h,cpp}`, `bala_motor.{h,cpp}`, `pid_service.{h,cpp}`를 수정하지 않는다.
- 속도 단위는 `counts/s` (cps), 부호는 엔코더와 동일하게 `앞 = +`, `뒤 = -`로 통일한다.
- `printStatus`의 기존 키와 순서는 그대로 두고 맨 끝에만 `spd_raw=%.1f spd=%.1f`를 추가한다. UDP 텔레메트리 포맷은 변경하지 않는다.
- `firmware/balance/src/wifi_secrets.h`는 절대 읽거나 만들지 않는다.

## Review Focus

1. **첫 읽기 스파이크 차단:** 부팅 직후 이전 엔코더 값(예: `3872`)이 들어와도 첫 호출은 기준점만 저장하고 `valid=false`, `rawAvgCps=0`, `filteredCps=0`을 반환해야 한다.
2. **`int32_t` 경계 오버플로 안전 차분:** `prevEnc = INT32_MAX`, `enc = INT32_MIN` 같은 랩어라운드에서도 부호 있는 정수 오버플로 UB 없이 `delta = +1`로 계산돼야 한다.
3. **비정상 `dtSec` 및 장시간 I2C 단절 방어:** `dtSec`가 NaN/Inf이거나 `< 0.001f`이면 상태를 오염시키지 않고 `valid=false`를 반환하고, `dtSec > 0.5f`이면 기준점을 현재 `(encL, encR)`로 재초기화하고 `filteredCps=0`, `valid=false`를 반환해야 한다.
4. **EMA 필터 및 `alpha` 경계:** `alpha=0.7f`에서 계단 입력에 지수 수렴하고, `alpha=0.0f`이면 `filteredCps == rawAvgCps`, NaN/`<0`/`>0.999f`도 안전하게 정규화돼야 한다.
5. **I2C 읽기 실패 시 `lastEncUs` 미갱신 (`main.cpp`):** `bala::readEncoders(l, r)`가 성공한 경우에만 `lastEncUs` 갱신 및 `wheelSpeedStep` 호출이 일어나, 1회 실패 후 다음 40ms 성공 때 실제 40ms `dtSec`로 정확한 평균 속도가 계산돼야 한다.

## 실제 표본

- **엔코더 실측 (`CLAUDE.md`, `SCRUM-361`, `SCRUM-365` 세션 21):**
  - 앞으로 굴리면 `+`, 뒤로 굴리면 `-`, 양쪽 부호 동일. 한 바퀴 ≈ `370~390` 카운트.
  - 기대 예시 1 (첫 읽기): `encL=3872, encR=3872, dtSec=0.02` → `valid=false, rawLeftCps=0, rawRightCps=0, rawAvgCps=0, filteredCps=0`.
  - 기대 예시 2 (앞으로 20ms 동안 +20카운트): `prev=(3872,3872) → enc=(3892,3892), dtSec=0.02, alpha=0.7` → `valid=true, rawLeftCps=+1000.0, rawRightCps=+1000.0, rawAvgCps=+1000.0, filteredCps=+300.0`.
  - 기대 예시 3 (뒤로 20ms 동안 -10카운트, 필터 끔 `alpha=0.0`): `prev=(100,100) → enc=(90,90), dtSec=0.02, alpha=0.0` → `valid=true, rawAvgCps=-500.0, filteredCps=-500.0`.

---

### 작업 1: 순수 C++ `wheel_speed` 모듈 및 PC 단위 테스트 구현

**Files:**
- Create: `firmware/balance/src/wheel_speed.h`
- Create: `firmware/balance/src/wheel_speed.cpp`
- Create: `firmware/balance/test/test_wheel_speed/test_main.cpp`
- Modify: `firmware/balance/platformio.ini`

**Interfaces (`firmware/balance/src/wheel_speed.h`):**
- `constexpr float kWheelSpeedDefaultAlpha = 0.7f;`
- `constexpr float kWheelSpeedMinDtSec = 0.001f;`
- `constexpr float kWheelSpeedMaxDtSec = 0.5f;`
- `struct WheelSpeedState { bool initialized; int32_t prevEncL; int32_t prevEncR; float filteredCps; };`
- `struct WheelSpeedOutput { bool valid; float rawLeftCps; float rawRightCps; float rawAvgCps; float filteredCps; };`
- `void wheelSpeedReset(WheelSpeedState& state);`
- `WheelSpeedOutput wheelSpeedStep(WheelSpeedState& state, int32_t encL, int32_t encR, float dtSec, float alpha = kWheelSpeedDefaultAlpha);`

- [ ] **Step 1: `platformio.ini` 등록 및 `wheel_speed.{h,cpp}`, `test_wheel_speed/test_main.cpp` 작성**
  - `firmware/balance/platformio.ini`의 `[env:native]` `build_src_filter` 끝에 `+<wheel_speed.cpp>`를 추가한다.
  - `firmware/balance/test/test_wheel_speed/test_main.cpp`에 Unity 테스트 케이스 8개를 작성한다:
    1. `test_first_sample_initializes_without_spike` (실제 표본 예시 1: 큰 초기값 `3872` → `valid=false`, 속도 모두 `0`)
    2. `test_forward_and_backward_raw_speed` (실제 표본 예시 2·3: `+20` in `0.02s` → `+1000 cps`, `-10` in `0.02s` → `-500 cps`)
    3. `test_left_right_average_speed` (`dL=+20, dR=+10` in `0.02s` → `rawLeft=+1000, rawRight=+500, rawAvg=+750`)
    4. `test_ema_smoothing_converges_and_alpha_zero_bypasses` (`alpha=0.7` 반복 시 `+1000`으로 수렴, 1틱 `300.0`, 2틱 `510.0`; `alpha=0.0`이면 즉시 `rawAvgCps`와 일치)
    5. `test_alpha_out_of_range_and_nan_normalized` (`alpha=NAN` → `0.7`, `alpha=-0.5` → `0.0`, `alpha=1.5` → `0.999`)
    6. `test_int32_wraparound_delta_safe` (`INT32_MAX -> INT32_MIN`은 `+1` → `+50 cps`, `INT32_MIN -> INT32_MAX`는 `-1` → `-50 cps`)
    7. `test_invalid_small_or_nan_dt_preserves_state` (`dt=0`, `dt=-0.02`, `dt=0.0005`, `dt=NAN`, `dt=INF` → `valid=false`, `prevEnc`·`filteredCps` 보존)
    8. `test_large_dt_reinitializes_baseline_and_clears_filter` (`dt=0.6f > kWheelSpeedMaxDtSec` → `valid=false`, `filteredCps=0`, 기준점이 새 `(encL, encR)`로 갱신되어 다음 정상 틱에서 스파이크 없음)
  - `wheel_speed.h`, `wheel_speed.cpp`를 설계 3.2절 규격대로 구현한다.

- [ ] **Step 2: PC 단위 테스트 실행해 통과 확인**
  - Run: `pio test -d firmware/balance -e native`
  - Expected: 기존 53개 + 신규 `test_wheel_speed` 8개 = **61개 모두 PASS**.

- [ ] **Step 3: 커밋**
  - `git add firmware/balance/platformio.ini firmware/balance/src/wheel_speed.h firmware/balance/src/wheel_speed.cpp firmware/balance/test/test_wheel_speed/test_main.cpp`
  - `git commit -m "feat(balance): add pure C++ wheel speed estimator and unit tests (SCRUM-366)"`

---

### 작업 2: `controlTask`, `ControlSnapshot`, `printStatus` 통합

**Files:**
- Modify: `firmware/balance/src/shared_state.h`
- Modify: `firmware/balance/src/main.cpp`

**Interfaces:**
- Consumes: `WheelSpeedState`, `WheelSpeedOutput`, `wheelSpeedReset`, `wheelSpeedStep` (`firmware/balance/src/wheel_speed.h`)
- Produces:
  - `ControlSnapshot`: 끝에 `float wheelSpeedRawCps; float wheelSpeedCps;` 추가 (`sharedStateInit`에서 `0.0f` 초기화).
  - `printStatus`: 맨 끝에만 `spd_raw=%.1f spd=%.1f` 추가.

- [ ] **Step 1: `shared_state.h` 및 `main.cpp` 수정**
  - `firmware/balance/src/shared_state.h`: `ControlSnapshot` 구조체 끝에 `float wheelSpeedRawCps;`와 `float wheelSpeedCps;`를 추가한다.
  - `firmware/balance/src/main.cpp`:
    - `#include "wheel_speed.h"` 추가.
    - `printStatus` 포맷 문자열 끝에 ` spd_raw=%.1f spd=%.1f\n`을 붙이고 `snap.wheelSpeedRawCps`, `snap.wheelSpeedCps`를 출력한다(기존 키·순서 무변경).
    - `controlTask` 로컬 변수 추가: `WheelSpeedState wheelSpeedState = {}; wheelSpeedReset(wheelSpeedState);`, `uint32_t lastEncUs = 0; bool hasLastEnc = false;`, `float wheelSpeedRawCps = 0.0f; float wheelSpeedCps = 0.0f;`.
    - `if (bala::readEncoders(l, r))` 성공 블록 안에서:
      - `encL = l; encR = r;`
      - `const float encDtSec = hasLastEnc ? static_cast<float>(nowUs - lastEncUs) / 1000000.0f : 0.0f;`
      - `lastEncUs = nowUs; hasLastEnc = true;`
      - `const WheelSpeedOutput ws = wheelSpeedStep(wheelSpeedState, encL, encR, encDtSec);`
      - `wheelSpeedRawCps = ws.valid ? ws.rawAvgCps : 0.0f;`
      - `wheelSpeedCps = ws.filteredCps;`
    - `ControlSnapshot snap = { ... , wheelSpeedRawCps, wheelSpeedCps };` 로 게시.

- [ ] **Step 2: PC 단위 테스트 + ESP32 펌웨어 빌드 검증**
  - Run: `pio test -d firmware/balance -e native`
  - Expected: **61/61 PASS**.
  - Run: `pio run -d firmware/balance`
  - Expected: `[SUCCESS]` (경고·오류 없음).

- [ ] **Step 3: 커밋**
  - `git add firmware/balance/src/shared_state.h firmware/balance/src/main.cpp`
  - `git commit -m "feat(balance): compute and print wheel speed in controlTask (SCRUM-366)"`
