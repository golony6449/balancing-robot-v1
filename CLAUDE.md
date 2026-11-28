# balancing-robot-v1

M5Stack Bala2 Fire(ESP32, 플래시 16MB, PSRAM 없음으로 보임) 밸런싱 로봇 펌웨어.

## 구성

- `backup/`: 공장 펌웨어 플래시 전체 덤프와 복원 방법
- `firmware/charge-only/`: 충전 전용 펌웨어(모터 정지, 4칸 배터리 아이콘). PlatformIO, `pio run -t upload`
- `docs/journal/`: 집필 노트. 책 『웹 개발자의 밸런싱 로봇 개발기』의 재료. 형식은 `thermostat-esp32`의 `docs/journal/`과 같다(이 노트에 대해, 사용자 발언 원문 그대로, 근거 표기 `실측`·`문헌 기반`·`추정`·`확인 필요`)

## 하드웨어 메모(실측)

- 시리얼: CH9102, COM4
- 내부 I2C(M5Unified `M5.In_I2C`): 0x3A Bala2 모터 보드, 0x68 IMU, 0x75 IP5306 전원 칩
- 모터 보드: 속도 레지스터 0x00(int16 BE x2), 엔코더 0x10(int32 BE x2)
- IP5306 잔량은 25% 단위로만 나온다. USB가 꽂혀 있으면 전원을 끌 수 없다.
- 화면은 매번 지우고 그리면 깜빡인다. `M5Canvas`(8비트 색)에 그린 뒤 `pushSprite`로 옮긴다.

## 규칙

- **충전 중에는 충전 모드로 전환한다.** 앞으로 만드는 모든 펌웨어(밸런싱 포함)는 USB 충전이 감지되면(`M5.Power.isCharging() == is_charging`) 모터를 멈추고 `firmware/charge-only`와 같은 충전 화면을 보여 준다. 충전 전용 펌웨어의 화면·모터 정지 코드를 재사용한다.
