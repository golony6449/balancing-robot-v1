# 1단계 1회차: IMU 읽기 뼈대와 B 버튼 유선 모드

- Jira: SCRUM-340(큰 일감), SCRUM-346(뼈대), SCRUM-370(유선 모드)
- 계획 라벨: `plan-balancing-robot`
- 회차: 1(앞 회차 없음)
- 배경: `docs/journal/2026-11-28-bala2-arrival-and-charge-mode.md`, 레포 `CLAUDE.md`의 "규칙"
- 분담: 이 회차는 뼈대다. **기울기 계산(`tiltFromAccel`)은 사용자가 SCRUM-347에서 직접 짠다. 구현하지 않는다.**

## Global Constraints

- 새 PlatformIO 프로젝트를 `firmware/balance/`에 만든다. 이 펌웨어가 2단계 이후에도 계속 자란다.
- `firmware/charge-only/`는 고치지 않는다. 필요한 코드(배터리 아이콘, 캔버스 그리기, 모터 정지)는 읽고 새 프로젝트로 옮겨 쓴다.
- `platformio.ini`는 `firmware/charge-only/platformio.ini`와 같은 값을 쓴다: `[env:bala2fire]`, `platform = espressif32`, `board = m5stack-fire`, `framework = arduino`, `upload_port = COM4`, `upload_speed = 921600`, `monitor_port = COM4`, `monitor_speed = 115200`, `lib_deps = m5stack/M5Unified@0.3.0`.
- **컴파일까지만 한다.** 기기에 굽거나 시리얼 포트를 열지 않는다(훅이 막는다). 굽기와 실기 확인은 Claude가 한다.
- 검사 명령: `pio run -d firmware/balance` (레포 루트에서). 단위 테스트는 없다(이 PC에 native 툴체인이 없다).
- 화면 글자는 ASCII만 쓴다(기본 폰트에 한글이 없다). 코드 주석은 한국어로 쓴다.
- **화면은 `M5Canvas`(8비트 색)에만 그리고 `pushSprite(0, 0)`으로 한 번에 옮긴다.** `M5.Display`에 직접 `fillScreen`하고 그리면 깜빡인다(실측, 집필 노트 6절). 캔버스는 `setup()`에서 한 번만 만든다.
- **이 회차에는 모터를 움직이는 함수를 만들지 않는다.** 모터 보드에 0이 아닌 속도를 쓰는 코드 경로가 없어야 한다. 모터 정지 명령은 `setup()`에서 가장 먼저, 이후 200ms마다 **모드와 상관없이** 보낸다.

## 실제 표본

하드웨어 사실(이 기기에서 확인한 것):

- 내부 I2C(`M5.In_I2C`) 스캔 결과(실측): `I2C devices: 0x3A 0x68 0x75` — 0x3A 모터 보드, 0x68 IMU(MPU6886), 0x75 IP5306 전원 칩
- 모터 보드 레지스터(문헌 기반, 실기에서 쓰기·읽기 성공): 0x00 = 속도 int16 big-endian × 2(왼쪽, 오른쪽), 0x10 = 엔코더 int32 big-endian × 2. I2C 속도 400000.
- 모터 정지 쓰기(실측으로 동작함): `M5.In_I2C.writeRegister(0x3A, 0x00, {0,0,0,0}, 4, 400000)`
- 충전 전용 펌웨어의 시리얼 출력(실측): `bat=75% CHARGING motor=ok enc=ok L=0 R=0`
- 배터리 잔량 `M5.Power.getBatteryLevel()`은 0·25·50·75·100 다섯 단계로만 나온다(IP5306). 충전 여부는 `M5.Power.isCharging() == m5::Power_Class::is_charging`.
- 부팅 로그에 `E (227) quad_psram: PSRAM ID read error ...`가 찍힌다(실측). 무시한다. PSRAM을 쓰지 않는다.
- M5Unified 0.3.0 IMU API(헤더 `utility/IMU_Class.hpp`에서 확인): `M5.Imu.update()`, `M5.Imu.getAccel(float*, float*, float*)`, `M5.Imu.getGyro(float*, float*, float*)`, `M5.Imu.isEnabled()`. 단위는 가속도 G, 자이로 deg/s(문헌 기반, 확인 필요).
- 버튼: `M5.BtnA.wasPressed()`, `M5.BtnB.wasPressed()` (`M5.update()` 뒤).

새 펌웨어가 낼 시리얼 출력(이 형식 그대로. 2단계 그래프 도구가 이 줄을 `key=value`로 나눠 읽는다):

부팅 시 한 번:

```
I2C devices: 0x3A 0x68 0x75
imu: enabled
```

IMU를 못 찾으면 두 번째 줄은 `imu: not found`.

100ms마다 한 줄(값은 예시):

```
t=12345 mode=NORMAL ax=0.012 ay=-0.034 az=0.998 gx=0.12 gy=-0.30 gz=0.05 tilt=nan bat=100 chg=1 motor=ok
```

- `t`: `millis()`
- `mode`: `NORMAL` | `WIRED` | `CHARGING`
- `ax ay az`: 소수 3자리, `gx gy gz`: 소수 2자리
- `tilt`: `tiltFromAccel()` 결과. `isnan`이면 `nan`, 아니면 소수 2자리. **이 회차에서는 항상 `nan`이 나와야 한다**(사용자가 아직 안 짰다).
- `bat`: 0~100, `chg`: 충전 중이면 1 아니면 0
- `motor`: 마지막 정지 명령 성공이면 `ok`, 실패면 `fail`

B 버튼을 누를 때마다 한 줄:

```
wired: on
```

또는 `wired: off`.

## 작업

### 작업 1: 프로젝트 뼈대(IMU 읽기, 화면, 시리얼) — SCRUM-346

**Files:**
- Create: `firmware/balance/platformio.ini`
- Create: `firmware/balance/src/main.cpp`
- Create: `firmware/balance/src/bala_motor.h`
- Create: `firmware/balance/src/bala_motor.cpp`
- Create: `firmware/balance/src/imu_reader.h`
- Create: `firmware/balance/src/imu_reader.cpp`
- Create: `firmware/balance/src/tilt.h`
- Create: `firmware/balance/src/tilt.cpp`
- Create: `firmware/balance/src/mode.h`
- Create: `firmware/balance/src/ui.h`
- Create: `firmware/balance/src/ui.cpp`
- Modify: `CLAUDE.md` ("구성"에 `firmware/balance/` 한 줄 추가)

핵심 인터페이스:

```cpp
// bala_motor.h — Bala2 모터 보드(I2C 0x3A). 이 회차에는 정지와 엔코더 읽기만 있다.
namespace bala {
constexpr uint8_t kMotorAddr = 0x3A;
constexpr uint8_t kRegSpeed = 0x00;    // int16 BE x2
constexpr uint8_t kRegEncoder = 0x10;  // int32 BE x2
constexpr uint32_t kI2cFreq = 400000;
bool stopMotors();                                 // 속도 0을 쓴다. 성공 여부
bool readEncoders(int32_t& left, int32_t& right);  // 실패하면 false
}  // namespace bala

// imu_reader.h
struct ImuSample {
  float ax, ay, az;  // G
  float gx, gy, gz;  // deg/s
  uint32_t tMs;      // millis()
  bool ok;           // 읽기 성공
};
bool imuBegin();       // M5.Imu.isEnabled() 결과. 시리얼에 "imu: enabled" / "imu: not found"
ImuSample imuRead();   // M5.Imu.update() 후 getAccel·getGyro

// tilt.h — 사용자가 SCRUM-347에서 작성한다
// 가속도(G)로 로봇의 앞뒤 기울기 각도(도)를 구한다. 계산할 수 없으면 NAN.
float tiltFromAccel(float ax, float ay, float az);

// mode.h — 헤더만, 하드웨어에 기대지 않는 순수 함수
enum class Mode { Normal, Wired, Charging };
Mode decideMode(bool wiredOn, bool charging);  // 작업 2에서 규칙 확정. 작업 1에서는 wiredOn=false로만 부른다
bool motorsAllowed(Mode m);                    // Normal일 때만 true(이 회차에서는 쓰지 않지만 2단계 이후 모터 경로가 이것을 거친다)
const char* modeName(Mode m);                  // "NORMAL" | "WIRED" | "CHARGING"

// ui.h
struct UiState {
  Mode mode;
  ImuSample imu;
  float tiltDeg;     // NAN 가능
  int batteryLevel;  // 0~100
  bool charging;
  bool motorOk;
};
void uiBegin();                  // 캔버스(8비트, 화면 크기) 생성. 실패하면 시리얼에 "canvas alloc failed"
void uiSetScreenOn(bool on);     // M5.Display.sleep()/wakeup(), 켤 때 밝기 40
void uiDraw(const UiState& s);   // Charging이면 충전 화면, 아니면 센서 화면. 화면이 꺼져 있으면 아무것도 안 한다
```

`tilt.cpp`는 아래처럼 비워 둔다(이 내용 그대로):

```cpp
#include "tilt.h"
#include <math.h>

// TODO(SCRUM-347): 사용자가 직접 작성한다.
// 가속도 세 축(ax, ay, az, 단위 G)으로 로봇의 앞뒤 기울기를 도(degree)로 돌려준다.
// 계산할 수 없으면 NAN을 돌려준다.
float tiltFromAccel(float ax, float ay, float az) {
  (void)ax;
  (void)ay;
  (void)az;
  return NAN;
}
```

`main.cpp` 동작:

1. `setup()`: `M5.begin(M5.config())` → **바로 `bala::stopMotors()`** → `Serial.begin(115200)` → 밝기 40 → `uiBegin()` → I2C 스캔 줄 출력(충전 전용 펌웨어의 `scanI2c()`와 같은 형식) → `imuBegin()`.
2. `loop()`: 매번 `M5.update()`. 시각은 `millis()`로 재고, 아래 주기는 서로 독립이다.
   - 10ms마다: `imuRead()`, `tiltFromAccel()`로 기울기 계산
   - 200ms마다: `bala::stopMotors()` — **모드와 상관없이 항상**. 결과를 `motorOk`에 둔다
   - 1000ms마다: `getBatteryLevel()`, `isCharging()` 읽기(I2C를 아끼려고 1초마다만)
   - 100ms마다: 시리얼 상태 줄 출력("실제 표본"의 형식 그대로)
   - 200ms마다: `uiDraw()`(화면이 켜져 있을 때)
   - A 버튼: 화면 끄기/켜기(`uiSetScreenOn`)
   - `delay(1)` 정도로 양보한다. 긴 `delay`는 쓰지 않는다.
3. 모드: 작업 1에서는 `decideMode(false, charging)`.

센서 화면(320×240, ASCII):

- 맨 위 줄: 왼쪽 `Bala2`, 그 오른쪽에 모드 표시(작업 2에서 `WIRED` 배지), 오른쪽 끝에 작은 4칸 배터리 아이콘(충전 중이면 번개)
- 가운데 큰 글씨: `TILT` 와 각도(`tiltDeg`가 NAN이면 `--`, 아니면 소수 1자리와 `deg`)
- 그 아래: `ACC x y z`(소수 2자리), `GYR x y z`(소수 1자리)
- 맨 아래: `A:screen  B:wired`
- IMU 읽기 실패(`ok == false`)면 ACC·GYR 줄에 `imu fail`

충전 화면: `firmware/charge-only`의 화면과 같은 구성(제목 `Bala2 charge mode`, 큰 4칸 배터리 아이콘·번개, `CHARGING`/`NOT CHARGING`, `motor: stopped`/`motor: I2C FAIL`). 엔코더 줄은 빼도 된다. 맨 아래 안내는 `B: wired mode`.

### 작업 2: B 버튼 유선 모드 — SCRUM-370

**Files:**
- Modify: `firmware/balance/src/mode.h`
- Modify: `firmware/balance/src/main.cpp`
- Modify: `firmware/balance/src/ui.cpp`

동작(사용자 원문: "B 키를 누르면 유선모드로 전환하게 해줘. 유선모드는 선이 연결되어있는 상황을 위한 것으로. 모터기동만 멈추고, 나머지는 센서측정 등 다른 기느은 동일하게 동작하는 모드야."):

- B 버튼(`M5.BtnB.wasPressed()`)을 누를 때마다 `wiredOn`을 뒤집고 시리얼에 `wired: on`/`wired: off`를 찍는다. 부팅 때는 꺼져 있다. 저장하지 않는다(RAM에만).
- `decideMode(wiredOn, charging)`: `wiredOn`이면 `Wired`, 아니고 `charging`이면 `Charging`, 둘 다 아니면 `Normal`. **유선 모드가 충전보다 먼저다**(USB를 꽂으면 거의 항상 충전 중이라, 그래도 센서 화면을 봐야 한다. 사용자 확인함).
- 유선 모드에서는 센서 측정, 시리얼, 센서 화면이 평소대로 돈다. 모터는 정지 명령이 계속 나간다.
- 센서 화면의 모드 표시: `Wired`면 주황 배경의 `WIRED` 배지, `Normal`이면 표시하지 않거나 회색 `NORMAL`.
- 충전 화면 맨 아래에 `B: wired mode` 안내가 있어, 충전 중에 B를 누르면 센서 화면(유선 모드)으로 넘어간다.

## Review Focus

1. `tiltFromAccel()`이 위의 비워 둔 모양 그대로 NAN만 돌려준다. `atan2` 등으로 기울기를 계산하는 코드가 어디에도 없다(사용자 몫).
2. 모터 보드에 0이 아닌 속도를 쓰는 코드가 없다. `bala::stopMotors()`가 `setup()`에서 `M5.begin` 바로 다음, 그리고 200ms마다 모드와 상관없이 불린다.
3. 화면은 캔버스에만 그리고 `pushSprite`로 옮긴다. 루프에서 캔버스를 다시 만들지 않는다. `M5.Display`에 직접 그리는 곳이 없다(sleep/wakeup/밝기 제외).
4. `decideMode`가 유선 모드를 충전보다 먼저 본다. B 버튼이 `wiredOn`을 뒤집고 `wired: on/off`를 찍는다.
5. 시리얼 상태 줄이 "실제 표본"의 키 이름·순서·소수 자리·`nan` 표기와 정확히 같다.
6. `firmware/charge-only/`의 파일이 바뀌지 않았다. `pio run -d firmware/balance`가 성공한다.
