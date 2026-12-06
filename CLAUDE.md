# balancing-robot-v1

M5Stack Bala2 Fire(ESP32, 플래시 16MB, PSRAM 없음으로 보임) 밸런싱 로봇 펌웨어.

## 구성

- `backup/`: 공장 펌웨어 플래시 전체 덤프와 복원 방법
- `firmware/charge-only/`: 충전 전용 펌웨어(모터 정지, 4칸 배터리 아이콘). PlatformIO, `pio run -t upload`
- `firmware/balance/`: 밸런싱 로봇 펌웨어(1단계: IMU 읽기 뼈대, B 버튼 유선 모드). PlatformIO, `pio run -t upload`
- `docs/journal/`: 집필 노트. 책 『웹 개발자의 밸런싱 로봇 개발기』의 재료. 형식은 `thermostat-esp32`의 `docs/journal/`과 같다(이 노트에 대해, 사용자 발언 원문 그대로, 근거 표기 `실측`·`문헌 기반`·`추정`·`확인 필요`)
- `tools/serial-plot/`: 시리얼 값을 PC에서 실시간 그래프로 보는 uv 프로젝트. 시리얼 원시 줄과 PC 단조 시각을 기록 파일로 남긴다
- `tools.py`: 레포 루트의 도구 실행기(표준 라이브러리만, `python tools.py <도구>`). 도구 목록은 `python tools.py list`

## 도구 사용 예(tools.py)

```
python tools.py plot                      # 시리얼 그래프(COM4, 기본 패널)
python tools.py build charge-only        # 펌웨어 컴파일만(기기에 굽지 않음)
python tools.py flash balance --port COM4 # 기기에 굽기
```

- `plot`에 준 상대 경로 인자는 `tools/serial-plot` 폴더 기준이다(예: 기록 파일, PNG 출력 경로). `tools.py`는 인자를 고치지 않고 그대로 넘긴다.

## 하드웨어 메모(실측)

- 시리얼: CH9102, COM4
- 내부 I2C(M5Unified `M5.In_I2C`): 0x3A Bala2 모터 보드, 0x68 IMU, 0x75 IP5306 전원 칩
- 모터 보드: 속도 레지스터 0x00(int16 BE x2), 엔코더 0x10(int32 BE x2)
- IP5306 잔량은 25% 단위로만 나온다. USB가 꽂혀 있으면 전원을 끌 수 없다.
- 화면은 매번 지우고 그리면 깜빡인다. `M5Canvas`(8비트 색)에 그린 뒤 `pushSprite`로 옮긴다.

## 규칙

- **충전 중에는 충전 모드로 전환한다.** 앞으로 만드는 모든 펌웨어(밸런싱 포함)는 USB 충전이 감지되면(`M5.Power.isCharging() == is_charging`) 모터를 멈추고 `firmware/charge-only`와 같은 충전 화면을 보여 준다. 충전 전용 펌웨어의 화면·모터 정지 코드를 재사용한다.
- **B 버튼은 유선 모드 전환이다(SCRUM-370).** 유선 모드는 선이 연결된 상황(개발·측정)을 위한 것으로, 모터만 멈추고(출력 0 유지) 센서 측정·화면·시리얼·스트리밍은 평소대로 동작한다. 화면에 유선 모드임을 표시한다. 유선 모드가 켜져 있으면 USB 충전이 감지돼도 충전 화면으로 넘어가지 않는다(추측, 확인 필요).
- Jira: 에픽 SCRUM-339, 계획 라벨 `plan-balancing-robot`
