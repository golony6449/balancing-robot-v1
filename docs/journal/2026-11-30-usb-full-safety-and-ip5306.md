# 2026-11-30 — `isCharging()`이 거짓말을 한 날: 불리언 API의 함정과 IP5306 비트 마스킹 (SCRUM-372)

## 이 노트에 대해

- **출처:** 2026-11-30 Antigravity 세션(밤, 이어서 진행). 실시간 태스크 구조(`SCRUM-342`)를 마친 직후, 모터 제어 단계(`SCRUM-344`)의 선행 안전 버그 **`SCRUM-372`(USB가 꽂혀 있으면 만충이어도 모터를 막기)**를 라이브러리 소스 분석 → Fail-Safe 설계 → 시니어 구현·Qwen 검토 → 실기 검증까지 끝낸 과정.
- **앞 노트:** [`2026-11-30-rtos-tasks-and-mutex.md`](2026-11-30-rtos-tasks-and-mutex.md)(끝부분 실측 로그에서 USB가 꽂혀 있는데도 `bat=100 chg=0 mode=NORMAL`이 찍힌 복선)
- **따옴표와 근거 표기:** 앞 노트와 같다. 사용자 발언은 원문 그대로, AI의 답은 요약. `실측`, `문헌 기반`, `추정`, `확인 필요`.
- **이날의 실측:**
  - 라이브러리 소스 코드 확인(`실측`): `M5Unified@0.3.0`의 `Power_Class.inl`, `Power_Class.hpp`, `IP5306_Class.inl`.
  - 실기 굽기 및 시리얼 12초 기록([`docs/journal/data/2026-11-30-usb-full-safety.log`](data/2026-11-30-usb-full-safety.log)): `usb_power: full (raw=3) motors_allowed=0`, `mode=CHARGING`, `chg=1`, 지터 `5000/5000/5000µs`.
  - 사용자 기기 확인(`실측`): `CHARGED (USB)` 화면, B 버튼 유선 모드 전환, USB 뽑기(재부팅 후 `NORMAL`)·다시 꽂기(`CHARGED (USB)`).

---

## 1. 사건 발단: USB가 꽂혀 있는데 `mode=NORMAL`?

- 사용자: "372 먼저 할까? 이 단계는 크게 알아볼거 없지 않아?"
- 사실 겉으로 보면 아주 작은 버그처럼 보였지만, **하드웨어 전원 칩 레지스터 동작과 안전장치 설계(Enum vs Boolean, Fail-Safe)**를 한 번에 배울 수 있는 알찬 주제였다.
- 바로 직전 `SCRUM-342` 실측 로그 마지막 줄에 이미 사고 현장(?)이 찍혀 있었다(`실측`):

```text
t=14420 mode=NORMAL ax=-0.003 ay=0.876 az=0.479 ... tilt=-61.34 bat=100 chg=0 motor=ok ...
```

- **무엇이 위험한가:**
  - USB 케이블이 `COM4`에 꽂혀 책상 위에 놓여 있는데도, 배터리가 100%가 되자 `chg=0` → `mode=NORMAL` → **`motorsAllowed(Mode::Normal) == true`**가 되어 버렸다.
  - 지금은 모터에 항상 속도 0만 보내니 문제가 없지만, 5단계(`SCRUM-344`)에서 모터를 돌리기 시작하면 **"책상 위에서 USB 꽂아 두고 충전하다가 완충되는 순간 바퀴가 갑자기 돌아 케이블을 감고 추락"**하는 사고로 직결된다.

---

## 2. 1분 소스 팩트 체크: `isCharging()`이 `full`을 `false`로 뭉개고 있었다

`M5Unified@0.3.0`의 `Power_Class.inl`(3773~3787, 3980~3983줄)을 직접 열어 보니 원인이 한눈에 드러났다(`실측`).

```cpp
// M5Unified Power_Class.inl:3780-3786 (IP5306 판정 로직)
bool flag;
if (!Ip5306.getBatteryCharge(&flag)) { return charge_state_t::io_error; }
if (!flag)                           { return charge_state_t::disabled; }
if (!Ip5306.readChargeActive(&flag)) { return charge_state_t::io_error; }
if (!flag)                           { return charge_state_t::not_charging; }
if (!Ip5306.readChargeFull(&flag))   { return charge_state_t::io_error; }
return flag ? charge_state_t::full : charge_state_t::charging;
```

```cpp
// M5Unified Power_Class.inl:3980-3983
bool Power_Class::isCharging(void) {
  return charge_states_any_charging.contains(getChargeState());
}
```

- `M5.Power.getChargeState()`는 IP5306의 상태를 정확히 4가지로 나눠 주고 있었다:
  - USB 꽂힘 + 충전 중 → `charge_state_t::charging` (`1`)
  - **USB 꽂힘 + 만충 → `charge_state_t::full` (`3`)**
  - USB 뽑힘 → `charge_state_t::not_charging` (`2`)
  - 충전 비활성화 → `charge_state_t::disabled` (`4`)
  - I2C 읽기 오류 등 → `io_error` (`-2`), `undetermined` (`-1`)
- 그런데 우리가 쓰고 있던 구형 호환 API **`M5.Power.isCharging()`**은 오직 `charging`일 때만 `true`이고, **`full`일 때는 `false`**를 돌려준다!
  - *"충전이 끝났으니 지금 전류를 밀어 넣고 있진 않다(not actively charging)"*는 말뜻만 보면 틀린 답은 아니지만, 우리가 원한 질문은 **"충전 중인가?"가 아니라 "USB 선이 꽂혀 있는가?"**였다.

> 웹 개발자 시선: 결제 상태가 `PENDING / IN_PROGRESS / COMPLETED / FAILED` 네 가지인데, 구형 불리언 헬퍼 `isInProgress()`만 보고 `COMPLETED`를 놓치는 전형적인 **Enum을 Boolean으로 뭉갠 버그**다. 질문이 잘못되면 API는 정직하게 틀린 안전 판정을 내린다.

---

## 3. "래퍼 안에서는 어떻게 값을 읽어?" — IP5306 레지스터와 비트 마스킹

- 사용자:
  > 아까 충전중이랑 충전됨 신호를 읽었잖아. 이건 m5stack 모듈이 래핑해놔서 불리언으로 쓸수있는거지?
  >
  > 래퍼 안에서는 어떻게 값을 읽어?

### 3.1 3겹 래핑 구조

하드웨어 전원 칩(IP5306, I2C 주소 `0x75`)은 `true`/`false`를 보내지 않는다. 칩 안에 번호가 붙은 1바이트(8비트)짜리 서랍(**레지스터**)들이 있고, `M5Unified`가 그걸 3겹으로 감싸 우리가 쓰기 쉬운 열거형으로 바꿔 준다(`실측`):

```text
우리 코드:   M5.Power.getChargeState()          → charge_state_t::full (3)
   ↓ (1겹)  Power_Class                         → 칩 종류(IP5306/AXP192 등) 차이 숨김
   ↓ (2겹)  Ip5306.readChargeActive / Full()    → 1바이트 읽고 & 0x08 비트 마스킹 → bool
하드웨어:    I2C 0x75 칩의 0x70·0x71번지 레지스터 → 8비트 숫자 1바이트 응답
```

### 3.2 `IP5306_Class.inl` 실제 코드 (`실측`, 80~96줄)

```cpp
// REG_READ0 = 0x70, REG_READ1 = 0x71 (IP5306 데이터시트 주소)
bool IP5306_Class::readChargeActive(bool* active) {
  uint8_t val = 0;
  if (!readRegister(0x70, &val, 1)) return false;  // I2C 0x75의 0x70번지 1바이트 읽기
  *active = (val & 0x08) != 0;                     // 3번 비트(0000 1000)만 뽑기
  return true;
}

bool IP5306_Class::readChargeFull(bool* full) {
  uint8_t val = 0;
  if (!readRegister(0x71, &val, 1)) return false;  // I2C 0x75의 0x71번지 1바이트 읽기
  *full = (val & 0x08) != 0;                       // 3번 비트(0000 1000)만 뽑기
  return true;
}
```

### 3.3 비트 마스킹(`val & 0x08`) 눈으로 따라가기

예를 들어 IP5306의 `0x70`번지에서 읽어 온 1바이트 `val`이 `0b0000_1010`(10진수 10)이었다고 하자. 우리가 궁금한 건 다른 비트가 아니라 **오른쪽에서 4번째(0번부터 세어 3번) 비트** 하나뿐이다.

```text
  val   = 0 0 0 0 1 0 1 0   (칩에서 읽어 온 1바이트)
& 0x08  = 0 0 0 0 1 0 0 0   (3번 비트만 1인 마스크)
─────────────────────────
  결과   = 0 0 0 0 1 0 0 0   → 0이 아님(!= 0) → true! (USB 전원 들어옴)
```

반대로 USB를 뽑아 3번 비트가 `0`이 되면:

```text
  val   = 0 0 0 0 0 0 1 0
& 0x08  = 0 0 0 0 1 0 0 0
─────────────────────────
  결과   = 0 0 0 0 0 0 0 0   → 0임 → false! (USB 전원 없음)
```

### 3.4 IP5306 주요 레지스터 지도 (`실측`, `IP5306_Class.inl`)

| 레지스터 주소 | 이름 | 쓰는 비트 | 마스크 / 연산 | 뜻 |
|---|---|---|---|---|
| `0x00` | `REG_SYS_CTL0` | bit 4 | `& 0x10` | 충전 기능 켜짐 여부(`getBatteryCharge`) |
| `0x70` | `REG_READ0` | bit 3 | `& 0x08` | **외부 전원(USB) 활성 여부**(`readChargeActive`) |
| `0x71` | `REG_READ1` | bit 3 | `& 0x08` | **만충 완료 여부**(`readChargeFull`) |
| `0x78` | `REG_READ4` | bit 7..4 | `data >> 4` | 배터리 잔량 4칸 LED 패턴(`0x00`→100%, `0x08`→75%, `0x0C`→50%, `0x0E`→25%, 그 외→0%) |

- **덤으로 풀린 예전 의문:** 첫날부터 `CLAUDE.md`에 적어 뒀던 *"IP5306 잔량은 25% 단위로만 나온다"*의 정체가 `0x78` 레지스터였다. 아날로그 전압을 정밀 측정하는 칩이 아니라, **보조배터리 LED 4개 중 몇 개가 켜졌는지**를 4비트로 알려 주는 칩이기 때문이다.

> 웹 개발자 시선: IP5306 칩은 작은 REST API 서버, 레지스터 번호(`0x70`, `0x71`, `0x78`)는 엔드포인트, 1바이트 안의 각 비트는 권한 비트플래그(`READ | WRITE | ADMIN`)다. `M5Unified`는 I2C로 raw 비트플래그를 받아와 깔끔한 `enum`으로 파싱해 주는 **SDK 클라이언트**다.

---

## 4. Fail-Safe 설계와 구현 (왜 시니어에게 맡겼나)

- 사용자: "고고"

### 4.1 구현 주체 판단 (AI 팀 분업 원칙)

- 앞선 `SCRUM-342`는 모터 속도 0 유지 + 인터페이스가 구체적이어서 DeepSeek(`$0.0244`)에 맡겼다.
- 반면 `SCRUM-372`는 **모터·전원 안전장치 코드(안전 핵심 경로)**이므로 규칙에 따라 **agy 시니어 서브에이전트**가 구현하고, **Qwen QA**로 검토(`$0.0101`, 1회차 `pass`, 지적 0건), **`flash_lite` 굽기 담당**으로 실기 확인하는 흐름을 탔다(PR #11).

### 4.2 핵심 설계: 모르면 막는다 (Fail-Safe)

`firmware/balance/src/mode.h`에 `UsbPowerState` 열거형을 도입하고, **오직 `Disconnected`일 때만 모터를 허용**하도록 설계했다. I2C 읽기 오류(`io_error`)나 `undetermined`처럼 상태를 알 수 없는 **`Unknown` 상태에서도 안전 쪽으로 모터를 차단**한다.

| `wiredOn` (B 버튼) | `UsbPowerState` | `isUsbPowerConnected()` | `decideMode()` | `motorsAllowed()` | 화면 표시 | 시리얼 `chg=` |
|---|---|---|---|---|---|---|
| `true` | *(무관)* | *(무관)* | `Mode::Wired` | **`false`** | 센서 화면 + `WIRED` 배지 | `1` 또는 `0` |
| `false` | `Charging` | `true` | `Mode::Charging` | **`false`** | 충전 화면 + `CHARGING` | `1` |
| `false` | **`Full`** | **`true`** | **`Mode::Charging`** | **`false`** | 충전 화면 + **`CHARGED (USB)`** | **`1`** |
| `false` | **`Unknown`** *(fail-safe)* | **`true`** | **`Mode::Charging`** | **`false`** | 충전 화면 + `USB UNKNOWN` | **`1`** |
| `false` | `Disconnected` | `false` | `Mode::Normal` | **`true`** | 센서 화면 + `NORMAL` | `0` |

- `main.cpp`: 부팅 시 1회 및 `usbPower` 상태가 바뀔 때마다 `usb_power: %s (raw=%d) motors_allowed=%d` 한 줄을 시리얼에 출력(반드시 `I2cGuard` 해제 뒤 출력).
- 기존 시리얼 상태 줄(`t=... filt=...`)의 키·순서는 그대로 유지해 `tools/serial-plot` 호환을 지켰다.
- `CLAUDE.md` 규칙 문구도 *"충전 중에는 충전 모드"*에서 *"USB 전원이 연결되어 있으면(충전 중·만충·상태 불명 포함) 모터를 막고 충전 화면"*으로 갱신했다.

---

## 5. 실기 검증 결과와 USB 뽑기 하드웨어 특성

### 5.1 시리얼 실측 (`flash_lite`, [`2026-11-30-usb-full-safety.log`](data/2026-11-30-usb-full-safety.log), `실측`)

```text
I2C devices: 0x3A 0x68 0x75
imu: enabled
gyro cal stats: n=291 mean=0.232,0.374,-0.124 std=0.288,0.615,0.272 maxdev=0.965,1.716,0.853 still=1 reason=ok
gyro offset: x=0.232 y=0.374 z=-0.124 source=measured
usb_power: full (raw=3) motors_allowed=0
jitter: n=200 min_us=5000 avg_us=5000 max_us=5000 over=0 screen=1
t=11431 mode=CHARGING ax=-0.035 ay=0.877 az=0.481 gx=0.12 gy=1.40 gz=-0.12 tilt=-61.25 bat=100 chg=1 motor=ok gyro=-0.20 cal=measured filt=-62.29
```

- 예측 그대로 USB 꽂힘 + 만충 상태에서 **`usb_power: full (raw=3) motors_allowed=0`**, **`mode=CHARGING`**, **`chg=1`**이 출력됐다.
- 200Hz 제어 주기 지터도 `min=5000 / avg=5000 / max=5000` (`over=0`)으로 오차 0µs 수준을 유지했다.

### 5.2 사용자 기기 확인과 USB 뽑기 재부팅 관찰(`실측`)

세 가지 항목을 사용자가 직접 기기에서 확인했다:
- 사용자:
  > 1. USB 꽂힌 지금 화면: 큰 배터리 + CHARGED (USB) + motor: stopped가 보이는지 응
  > 2. 응
  > 3. 응. 근데 뽑으면 재부팅 되고 그 후에 너가 말한 동작대로 움직여.
- **실측 메모(M5Stack Fire 하드웨어 특성):**
  - USB를 뽑는 순간 보드가 한 번 재부팅된 뒤 `NORMAL` 센서 화면으로 들어온다(`실측`).
  - IP5306 전원 경로가 USB 5V에서 내부 배터리 승압(Boost)으로 갈아타는 순간의 짧은 전압 강하, 또는 CH9102 시리얼 칩의 DTR/RTS 리셋 라인 흔들림 때문으로 보인다(`추정`).
  - 밸런싱 로봇 안전 관점에서는 오히려 장점이다: USB를 뽑으면 자연스럽게 재부팅 → 4초 자이로 보정 → 배터리 단독 `NORMAL`로 깨끗하게 출발하고, 다시 USB를 꽂으면 재부팅 없이 즉시 `CHARGED (USB)` 화면으로 넘어가 모터를 차단한다.
- PR #11 머지, `SCRUM-372` 완료. 이로써 5단계 모터 제어(`SCRUM-344`)의 안전 선행 조건이 미리 해소됐다.

---

## 책 소재: 장 구성 메모

앞 노트 「크래시 없이 조용히 틀린다」 뒤의 짧은 안전장치 에피소드. 가제: **「`isCharging()`이 거짓말을 한 날: 불리언 API의 함정과 비트 마스킹」**

1. **사건 발단:** USB를 꽂아 뒀는데 `bat=100 chg=0 mode=NORMAL` — 완충되는 순간 책상 위에서 바퀴가 돌 뻔한 안전 구멍
2. **SDK 아래를 열어 보니:** `IP5306_Class.inl`의 `0x70`/`0x71` 레지스터 1바이트 읽기와 `val & 0x08` 이진수 비트 마스킹(그리고 배터리가 25% 단위인 진짜 이유 `0x78` LED 4칸)
3. **Enum vs Boolean & Fail-Safe:** 질문이 잘못되면 API는 정직하게 위험한 답을 준다. `Disconnected`가 아니면(`Unknown` 포함) 무조건 막는 Fail-Safe 상태표
4. **실기 확인:** `usb_power: full (raw=3) motors_allowed=0`, `CHARGED (USB)`, 그리고 USB를 뽑으면 재부팅 뒤 보정을 거쳐 `NORMAL`로 시작하는 M5Stack Fire의 개성
5. **다음 장 예고:** 이제 실시간 태스크(`SCRUM-342`)와 USB 안전장치(`SCRUM-372`)가 모두 갖춰졌다. 다음은 **4단계 `SCRUM-343` — 센서 데이터를 와이파이로 홈서버에 스트리밍하기**.
