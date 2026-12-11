# 엔코더 바퀴 속도 계산 설계 (SCRUM-366)

- **작성일:** 2026-12-11
- **Jira:** `SCRUM-366` (상위 `SCRUM-345` 속도·위치 루프를 더해 혼자 서기 / 에픽 `SCRUM-339`)
- **역할 합의:** 사용자 선택(`A, 1`)에 따라 설계 합의 후 AI 워크플로우로 구현·검증·굽기를 진행하고, 사용자는 실기 손 굴리기 검증을 확인한다.

---

## 1. 목적과 범위

### 목적
- 50Hz(20ms)마다 읽는 좌·우 엔코더 누적 카운트(`encL`, `encR`)와 실제 경과 시간(`dtSec`)으로 바퀴 속도(`counts/s`, `앞 = +`)를 계산한다.
- 양자화 계단 잡음(1카운트 / 20ms = 50 cps)을 줄이기 위해 원시 속도(`rawAvgCps`)와 가벼운 EMA 필터 속도(`filteredCps`)를 함께 계산해, 다음 일감 `SCRUM-367`(속도 루프로 목표 각도 조정)의 입력으로 바로 넘길 수 있게 한다.

### 목표 (Goals)
1. **순수 C++ 모듈 (`wheel_speed.{h,cpp}`):** Arduino·M5·FreeRTOS 의존성 없이 분리해 `pio test -e native`(Unity)로 정방향·역방향·EMA 수렴·첫 읽기 스파이크 차단·int32 경계 오버플로·비정상 dt 방어를 검증한다.
2. **실측 `dtSec` 기반 계산:** `bala::readEncoders(l, r)` 성공 시각(`micros()`) 차이를 써 I2C 1회 누락 시에도 평균 속도가 정확히 계산되고, 장시간 끊김(`> 0.5s`) 뒤에는 기준점을 재초기화해 스파이크를 막는다.
3. **관측 가능성:** `ControlSnapshot`과 시리얼 상태 줄(`printStatus`) 맨 끝에 `spd_raw=` `spd=`를 추가해 유선 모드에서 손으로 굴리며 원시 계단값과 필터값을 바로 비교할 수 있게 한다.

### 비목표 (Non-Goals)
- 속도 루프 PID 제어 및 목표 각도 조정(`SCRUM-367`), UDP 텔레메트리 포맷·홈서버 DB 스키마 변경, 엔코더 읽기 주기(50Hz) 변경, 기존 각도 PID(`angle_pid`)·안전 게이트(`motor_safety`)·토글(`balance_toggle`) 동작 변경.

### 금지 사항 (Anti-Goals)
- 부팅 직후 이전 엔코더 누적값으로 첫 틱 속도가 수만 cps로 튀는 스파이크, 기존 `printStatus` 키 순서 변경, 기존 모터 안전 규칙 및 각도 PID 튜닝 값(NVS `50/1/2/2`) 훼손.

---

## 2. 검토한 접근법과 선택

| 접근법 | 내용 | 장단점 | 선택 |
|---|---|---|---|
| **방식 1: 순수 C++ `wheel_speed` + 원시/EMA 동시 계산** | 50Hz `Δenc / dtSec`(`counts/s`, `앞 = +`)와 EMA(`α = 0.7`, τ ≈ 50ms)를 함께 계산해 `spd_raw`·`spd`로 출력 | 계단 잡음과 필터 효과를 한 번에 비교 가능, `SCRUM-367`이 `filteredCps`를 그대로 바로 사용 | **채택 (사용자 선택)** |
| 방식 2: 원시 차분만 먼저 구현 | 필터 없이 `Δenc / dtSec`만 계산 | 단순하지만 `SCRUM-367` 때 필터 계층을 다시 추가해야 함 | 미채택 |

---

## 3. 상세 설계

### 3.1 부호와 단위 규약 (`SCRUM-361` 실측 근거)
- `encL`, `encR`: 앞으로 굴리면 `+`, 뒤로 굴리면 `-` (양쪽 부호 동일, 한 바퀴 ≈ 370~390카운트).
- 속도 단위: **`counts/s` (cps)**, `앞 = +`, `뒤 = -`.
  - 참고 실측 스케일: 제자리 균형 시 `0 ~ 250 cps`, 최대 출력(`600`) 가속 시 `1,500 ~ 1,700 cps`.

### 3.2 `wheel_speed.{h,cpp}` 인터페이스와 수식
- 상수:
  - `constexpr float kWheelSpeedDefaultAlpha = 0.7f;` (50Hz에서 시간 상수 `τ ≈ 0.047초`)
  - `constexpr float kWheelSpeedMinDtSec = 0.001f;` (1ms 미만 방어)
  - `constexpr float kWheelSpeedMaxDtSec = 0.5f;` (500ms 초과 장시간 단절 시 기준점 재초기화)
- 구조체 & 함수:
  - `struct WheelSpeedState { bool initialized; int32_t prevEncL; int32_t prevEncR; float filteredCps; };`
  - `struct WheelSpeedOutput { bool valid; float rawLeftCps; float rawRightCps; float rawAvgCps; float filteredCps; };`
  - `void wheelSpeedReset(WheelSpeedState& state);`
  - `WheelSpeedOutput wheelSpeedStep(WheelSpeedState& state, int32_t encL, int32_t encR, float dtSec, float alpha = kWheelSpeedDefaultAlpha);`
- 계산 규칙:
  1. **첫 호출 (`!state.initialized`):** `prevEncL = encL`, `prevEncR = encR`, `initialized = true`, `filteredCps = 0.0f` 저장 후 `{false, 0, 0, 0, 0}` 반환.
  2. **비정상 `dtSec`:**
     - `!std::isfinite(dtSec) || dtSec < kWheelSpeedMinDtSec` → 상태 미변경, `{false, 0, 0, 0, state.filteredCps}` 반환.
     - `dtSec > kWheelSpeedMaxDtSec` → 기준점을 `(encL, encR)`로 재동기화하고 `filteredCps = 0.0f`, `{false, 0, 0, 0, 0}` 반환.
  3. **`alpha` 정규화:** `!std::isfinite(alpha)`면 `kWheelSpeedDefaultAlpha`, `< 0.0f`면 `0.0f`(필터 끔), `> 0.999f`면 `0.999f`.
  4. **오버플로 안전 차분:** `int32_t dL = static_cast<int32_t>(static_cast<uint32_t>(encL) - static_cast<uint32_t>(state.prevEncL));` (R도 동일).
  5. **속도·EMA:**
     - `rawLeftCps = dL / dtSec`, `rawRightCps = dR / dtSec`, `rawAvgCps = 0.5f * (rawLeftCps + rawRightCps)`
     - `state.filteredCps = a * state.filteredCps + (1.0f - a) * rawAvgCps`
     - 반환 `{true, rawLeftCps, rawRightCps, rawAvgCps, state.filteredCps}`.

### 3.3 `controlTask` · `shared_state` · `printStatus` 통합
- `controlTask` (`main.cpp`):
  - `bala::readEncoders(l, r)` 성공 시에만 `micros()` 경과 시간 `encDtSec`를 구해 `wheelSpeedStep(wheelSpeedState, l, r, encDtSec)` 호출.
  - `wheelSpeedRawCps`, `wheelSpeedCps`를 스냅샷에 실어 게시 (`ControlSnapshot` 끝에 두 float 필드 추가).
- `printStatus` (`main.cpp`):
  - 기존 키·순서 끝에 `spd_raw=%.1f spd=%.1f`만 추가.

### 3.4 검증 계획
1. **PC 단위 테스트 (`pio test -d firmware/balance -e native`):** `test_wheel_speed` (첫 읽기 스파이크 방지, 정방향·역방향 속도, 좌우 차등 평균, EMA 수렴, `alpha=0` 필터 끄기, `int32` 경계 랩어라운드, `dt <= 0`·NaN·과대 `dt > 0.5s` 방어).
2. **ESP32 빌드 (`pio run -d firmware/balance`):** 경고·오류 없이 통과.
3. **실기 확인 (`COM4` 유선 모드):** 정지 시 `spd_raw=0.0 spd=0.0`, 손으로 앞/뒤로 굴렸을 때 각각 `+`/`-` 속도(`counts/s`)와 EMA 부드러움 확인, 200Hz 지터 `over=0` 유지 확인.
