# 2026-11-30 — 불리언 API가 숨긴 안전 구멍과 IP5306 레지스터 비트 마스킹 (SCRUM-372)

## 이 노트에 대해

- **출처:** 2026-11-30 Antigravity 세션(밤). 실시간 태스크 구조(`SCRUM-342`)를 마친 직후, 모터 단계(`SCRUM-344`)의 선행 안전 버그 **`SCRUM-372`(USB가 꽂혀 있으면 만충이어도 모터를 막기)**를 원인 분석 → 수정 → 실기 검증까지 끝낸 과정.
- **앞 노트:** [`2026-11-30-rtos-tasks-and-mutex.md`](2026-11-30-rtos-tasks-and-mutex.md)(끝부분 로그에서 USB가 꽂혀 있는데도 `bat=100 chg=0 mode=NORMAL`이 찍힌 복선)
- **따옴표와 근거 표기:** 앞 노트와 같다. 사용자 발언은 원문 그대로, AI의 답은 요약. `실측`, `문헌 기반`, `추정`, `확인 필요`.
- **이날의 실측:**
  - 라이브러리 소스 코드 확인(`실측`): `M5Unified@0.3.0`의 `Power_Class.inl`, `IP5306_Class.inl`.
  - 실기 굽기 및 시리얼 12초 기록([`docs/journal/data/2026-11-30-usb-full-safety.log`](data/2026-11-30-usb-full-safety.log)): `usb_power: full (raw=3) motors_allowed=0`, `mode=CHARGING`, `chg=1`.
  - 사용자 기기 확인: `CHARGED (USB)` 화면, B 버튼 유선 모드 전환, USB 뽑기(재부팅 후 `NORMAL`)·다시 꽂기(`CHARGED (USB)`).

---

## 1. 왜 USB를 꽂아 뒀는데 `mode=NORMAL`이 됐을까?

- 사용자: "372 먼저 할까? 이 단계는 크게 알아볼거 없지 않아?"
- 방금 `SCRUM-342` 정식 펌웨어 시리얼 로그에서도 현장이 그대로 잡혔었다(`실측`):
  `t=14420 mode=NORMAL ... bat=100 chg=0 motor=ok` — USB 케이블이 `COM4`에 꽂혀 있는데도 `NORMAL`(모터 허용) 상태였다.
- 지금은 모터에 0만 쓰니 괜찮지만, 5단계(`SCRUM-344`)에서 모터를 돌리기 시작하면 **책상 위에 USB를 꽂아 둔 채 완충되는 순간 바퀴가 갑자기 돌아 케이블을 휘감거나 떨어질 수 있는 위험한 버그**다.

### 1.1 `M5Unified` 소스를 열어 보니 1분 만에 잡힌 원인

`M5Unified@0.3.0`의 `Power_Class.inl`(3773~3787, 3980~3983줄)을 직접 확인했다(`실측`).

- IP5306 전원 칩(`0x75`)은 **USB 전원 공급 여부**와 **만충 완료 여부**를 따로 알고 있어서, `M5.Power.getChargeState()`는 아래처럼 정확히 구분해 돌려준다:
  - USB 꽂힘 + 충전 중 → `m5::charge_state_t::charging` (`1`)
  - **USB 꽂힘 + 만충 → `m5::charge_state_t::full` (`3`)**
  - USB 뽑힘 → `m5::charge_state_t::not_charging` (`2`)
  - 충전 비활성화 → `m5::charge_state_t::disabled` (`4`)
  - I2C 읽기 실패 등 → `io_error` (`-2`), `undetermined` (`-1`)
- 그런데 기존 코드가 쓰던 **`M5.Power.isCharging()`**은 오직 `charging`일 때만 `true`이고, **`full`일 때는 `false`를 반환**한다.

> 웹 개발자 시선: 주문 상태가 `PENDING / PAID / COMPLETED / CANCELED` 4가지인데, `isPaid()` 같은 구형 불리언 헬퍼만 보고 `COMPLETED`를 놓쳐서 생기는 전형적인 **Enum을 Boolean으로 뭉갠 버그**다. 안전장치는 언제나 불리언이 아니라 전체 상태 열거형으로 판정해야 한다.

---

## 2. "래퍼 안에서는 어떻게 값을 읽어?" — IP5306 레지스터와 비트 마스킹

- 사용자:
  > 아까 충전중이랑 충전됨 신호를 읽었잖아. 이건 m5stack 모듈이 래핑해놔서 불리언으로 쓸수있는거지?
  >
  > 래퍼 안에서는 어떻게 값을 읽어?
- 맞다. 하드웨어 전원 칩은 `true`/`false`를 보내지 않고 **레지스터(칩 안의 주소 붙은 서랍)의 1바이트(8비트) 숫자**를 보낸다. `M5Unified`가 그걸 3겹으로 감싸서 불리언과 열거형으로 바꿔 준다(`실측`, `IP5306_Class.inl` 80~96줄):

```cpp
// I2C 주소 0x75(IP5306)의 0x70번지(REG_READ0)에서 1바이트를 읽음
bool IP5306_Class::readChargeActive(bool* active) {
  uint8_t val = 0;
  if (!readRegister(0x70, &val, 1)) return false;
  *active = (val & 0x08) != 0;  // 3번 비트(이진수 0000 1000)만 마스킹 → bool
  return true;
}

// 0x71번지(REG_READ1)에서 1바이트를 읽음
bool IP5306_Class::readChargeFull(bool* full) {
  uint8_t val = 0;
  if (!readRegister(0x71, &val, 1)) return false;
  *full = (val & 0x08) != 0;    // 3번 비트(이진수 0000 1000)만 마스킹 → bool
  return true;
}
```

- **한 줄씩 따라가기:**
  1. ESP32가 I2C로 *"0x75 칩의 0x70번지 1바이트 줘"* 하고 읽는다.
  2. 받은 8비트 중 데이터시트에 약속된 **3번 비트(`0x08` = `0000_1000`)**만 비트 AND(`&`)로 뽑아 `bool`로 바꾼다.
  3. 그 위 계층인 `Power_Class::getChargeState()`(`Power_Class.inl` 3780~3787줄)가 세 가지 비트를 순서대로 읽어 최종 `charge_state_t`를 결정한다:
     - `0x00`번지 bit4(충전 허용 설정)가 0 → `disabled`
     - `0x70`번지 bit3(외부 전원 활성)이 0 → `not_charging`
     - `0x71`번지 bit3(만충 완료)이 1 → `full`, 0 → `charging`
- **덤으로 풀린 궁금증 — 왜 배터리가 25% 단위로만 나오나?**
  - 같은 파일 `IP5306_Class.inl`(48~61줄)을 보면 `getBatteryLevel()`이 `0x78`번지(`REG_READ4`) 1바이트를 읽어 상위 4비트(보조배터리 LED 4칸 패턴: `0x00`→100, `0x08`→75, `0x0C`→50, `0x0E`→25, 그 외→0)로 번역한다. 아날로그 전압계(ADC)가 아니라 **보조배터리 4칸 LED 비트**를 읽는 칩이기 때문이다.

> 웹 개발자 시선: IP5306 칩은 작은 REST API 서버, 레지스터 번호(`0x70`, `0x71`, `0x78`)는 엔드포인트, 1바이트 안의 비트들은 권한 비트플래그(`READ | WRITE | ADMIN`)다. `M5Unified`는 raw 비트플래그를 깔끔한 `enum`으로 파싱해 주는 SDK 클라이언트 역할을 한다.

---

## 3. 수정 설계(Fail-Safe)와 agy 워크플로우 실행

- 모터·전원 안전장치 코드(안전 핵심 경로)이므로 구현 주체는 **agy 시니어 서브에이전트**, 검토는 **Qwen QA**, 굽기는 **`flash_lite` 서브에이전트**로 진행했다(PR #11).
- **핵심 설계 — Fail-Safe(모르면 막는다):**
  - `mode.h`에 `enum class UsbPowerState { Disconnected, Charging, Full, Unknown };` 도입.
  - `isUsbPowerConnected(s)`는 오직 `Disconnected`일 때만 `false`를 돌려주고, `Charging`·`Full`은 물론 I2C 읽기 실패 등으로 상태를 모르는 **`Unknown`에서도 `true`(모터 차단)**로 판정한다.
  - 화면(`ui.cpp`): 만충 상태에서는 `CHARGED (USB)` 문구를 표시해 "충전이 끝났지만 USB 때문에 모터가 막혀 있음"이 한눈에 보이게 했다.
  - 기존 시리얼 상태 줄(`t=... filt=...`)의 키·순서는 유지하고 `chg=`에 `isUsbPowerConnected` 결과(`1`/`0`)를 실었다.
  - `CLAUDE.md` 규칙도 "충전 중"에서 "USB 전원 연결 시(충전 중·만충·상태 불명 포함)"로 갱신했다.
- **검증 비용(`실측`):** Qwen QA 1회차 **`pass`(지적 0건, `$0.0101`)**.

---

## 4. 실기 검증 결과와 USB 뽑기 하드웨어 메모

### 4.1 시리얼 실측 (`flash_lite`, [`2026-11-30-usb-full-safety.log`](data/2026-11-30-usb-full-safety.log), `실측`)

```text
I2C devices: 0x3A 0x68 0x75
imu: enabled
gyro offset: x=0.232 y=0.374 z=-0.124 source=measured
usb_power: full (raw=3) motors_allowed=0
jitter: n=200 min_us=5000 avg_us=5000 max_us=5000 over=0 screen=1
t=11431 mode=CHARGING ax=-0.035 ay=0.877 az=0.481 gx=0.12 gy=1.40 gz=-0.12 tilt=-61.25 bat=100 chg=1 motor=ok gyro=-0.20 cal=measured filt=-62.29
```

- USB 꽂힘 + 만충 상태에서 정확히 `usb_power: full (raw=3) motors_allowed=0`, `mode=CHARGING`, `chg=1`이 찍혔다.
- 지터도 `min=5000 / avg=5000 / max=5000` (`over=0`)으로 200Hz 고정 주기가 그대로 유지됐다.

### 4.2 사용자 눈 확인과 뜻밖의 하드웨어 관찰(`실측`)

- 사용자:
  > 1. USB 꽂힌 지금 화면: 큰 배터리 + CHARGED (USB) + motor: stopped가 보이는지 응
  > 2. 응
  > 3. 응. 근데 뽑으면 재부팅 되고 그 후에 너가 말한 동작대로 움직여.
- **실측 메모:** USB를 뽑는 순간 보드가 한 번 재부팅된 뒤 `NORMAL` 센서 화면으로 진입한다(`실측`). IP5306 전원 경로가 USB 5V에서 배터리 승압으로 넘어갈 때의 순간 전압 강하 또는 CH9102 시리얼 리셋 라인 흔들림 때문으로 보인다(`추정`).
- 밸런싱 로봇 입장에서는 오히려 안전에 유리하다: USB를 뽑으면 자연스럽게 재부팅 → 4초 자이로 보정 → 배터리 단독 `NORMAL`로 깨끗하게 출발하고, 다시 USB를 꽂으면 재부팅 없이 즉시 `CHARGED (USB)`로 모터를 차단한다.
- PR #11 머지 및 `SCRUM-372` 완료 처리.

---

## 책 소재: 장 구성 메모

앞 노트 「크래시 없이 조용히 틀린다」 뒤 짧은 막간(또는 안전장치 절). 가제: **「`isCharging()`이 거짓말을 한 날: 불리언 API의 함정과 비트 마스킹」**

1. **사건 발단:** USB를 꽂아 뒀는데 `bat=100 chg=0 mode=NORMAL` — 만충되는 순간 책상 위에서 바퀴가 돌 뻔한 안전 버그
2. **SDK 내부 뜯어보기:** `IP5306_Class.inl`의 `0x70`/`0x71` 레지스터 1바이트 읽기와 `val & 0x08` 비트 마스킹, 그리고 배터리가 25% 단위로 나오는 이유(`0x78` LED 4칸)
3. **Enum vs Boolean & Fail-Safe:** 상태를 `bool`로 뭉개면 구멍이 생긴다. 모르는 상태(`Unknown`)도 무조건 막는 Fail-Safe 설계
4. **실기 확인:** `usb_power: full (raw=3) motors_allowed=0`, `CHARGED (USB)`, 그리고 USB를 뽑으면 재부팅 후 `NORMAL`로 시작하는 M5Stack Fire의 개성
