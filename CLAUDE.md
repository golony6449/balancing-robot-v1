# balancing-robot-v1

M5Stack Bala2 Fire(ESP32, 플래시 16MB, PSRAM 없음으로 보임) 밸런싱 로봇 펌웨어.

## 구성

- `backup/`: 공장 펌웨어 플래시 전체 덤프와 복원 방법
- `firmware/charge-only/`: 충전 전용 펌웨어(모터 정지, 4칸 배터리 아이콘). PlatformIO, `pio run -t upload`
- `firmware/balance/`: 밸런싱 로봇 펌웨어(1단계: IMU 읽기 뼈대, B 버튼 유선 모드). PlatformIO, `pio run -t upload`
- `docs/journal/`: 집필 노트. 책 『웹 개발자의 밸런싱 로봇 개발기』의 재료. 형식은 `thermostat-esp32`의 `docs/journal/`과 같다(이 노트에 대해, 사용자 발언 원문 그대로, 근거 표기 `실측`·`문헌 기반`·`추정`·`확인 필요`)
- `tools/serial-plot/`: 시리얼 값을 PC에서 실시간 그래프로 보는 uv 프로젝트. 시리얼 원시 줄과 PC 단조 시각을 기록 파일로 남긴다
- `tools/sim/`: PC 시뮬레이터 uv 프로젝트. 제어 순서는 `firmware/balance/src/control_step.*`에 있고 펌웨어와 시뮬레이터가 같은 코드를 컴파일해 같이 쓴다
- `tools.py`: 레포 도구 실행기(파이썬 표준 라이브러리만 사용). `python tools.py list`, `python tools.py build balance`, `python tools.py flash balance --port COM4`, `python tools.py plot --port COM4`, `python tools.py drive [--dry-run]`(PC 키보드 조종, `#drv1` 송신, SCRUM-439), `python tools.py sim [시나리오|--live]`(PC 시뮬레이터·실시간 놀이터, SCRUM-454·455)
- 조종 명령 `#drv1`(SCRUM-438): PC → 로봇 UDP 포트 5051(`DRIVE_PORT`), mDNS `bala2-v1.local`, 서명은 텔레메트리와 같은 HMAC 키. 파서·목표 상태는 `firmware/balance/src/drive_cmd.*`, 텔레메트리 샘플은 14열(`drv_v`·`drv_w` 추가)

## 하드웨어 메모(실측)

- 시리얼: CH9102, COM4
- 내부 I2C(M5Unified `M5.In_I2C`): 0x3A Bala2 모터 보드, 0x68 IMU, 0x75 IP5306 전원 칩
- 모터 보드: 속도 레지스터 0x00(int16 BE x2), 엔코더 0x10(int32 BE x2)
- 모터 방향(SCRUM-361): 양쪽 같은 +명령이면 두 바퀴가 함께 **뒤**(화면 반대쪽)로 간다. 엔코더는 **앞으로 굴리면 +**, 양쪽 부호 같음. 즉 명령과 엔코더 부호가 반대다. 한 바퀴 약 370~390카운트(손 측정). +150에서 약 350카운트/초.
- 밸런싱 시작 및 출력 상한(SCRUM-365): NORMAL(USB 분리·유선 꺼짐) 안전 대기에서 A를 0.5초 길게 누르면 밸런싱 토글이 켜져 손을 떼도 유지되며(20ms마다 100ms 임대 갱신), 기울기·센서·비상 정지 래치나 모드 변경 시 자동 해제된다. 펌웨어 출력 상한은 `bala::kMotorLimit`(600/1023, 약 59%).
- IP5306 잔량은 25% 단위로만 나온다. USB가 꽂혀 있으면 전원을 끌 수 없다.
- 화면은 매번 지우고 그리면 깜빡인다. `M5Canvas`(8비트 색)에 그린 뒤 `pushSprite`로 옮긴다.
- 화면 전체를 `pushSprite`로 옮기는 데 시간이 걸려, 자주 그리면 같은 루프의 IMU 읽기가 밀린다(보정 카운트다운을 100ms마다 그렸을 때 2.5초 샘플이 약 250개 → 175개). 바뀔 때만 그린다.
- 한글은 기본 폰트에 없다. M5GFX 내장 `fonts::efontKR_10/12/14/16/24`로 쓰고(`setFont`), 다 쓴 뒤 `fonts::Font0`으로 되돌린다. 넣으면 펌웨어가 약 1.6MB로 커진다(PlatformIO `m5stack-fire` 앱 영역 6.5MB 안, 공장 파티션의 1.25MB는 넘음).

## 규칙

- **USB 전원이 연결되어 있으면 만충이어도 모터를 막고 충전 화면을 보여 준다(SCRUM-372).** 앞으로 만드는 모든 펌웨어(밸런싱 포함)는 `M5.Power.getChargeState()`가 `charging`·`full`·오류 등 안전 불명 상태이면 모터를 막고 `firmware/charge-only`와 같은 충전 화면을 보여 준다(`not_charging` 등 명확히 분리된 상태에서만 모터 허용). 유선 모드(B)가 켜져 있으면 충전 화면으로 넘어가지 않되 모터는 계속 정지한다.
- **B 버튼은 유선 모드 전환이다(SCRUM-370).** 유선 모드는 선이 연결된 상황(개발·측정)을 위한 것으로, 모터만 멈추고(출력 0 유지) 센서 측정·화면·시리얼·스트리밍은 평소대로 동작한다. 화면에 유선 모드임을 표시한다. 유선 모드가 켜져 있으면 USB 충전이 감지돼도 충전 화면으로 넘어가지 않는다(사용자 확인 2026-11-28).
- **모터 명령은 반드시 안전 게이트(`motor_safety`, SCRUM-362)를 거친다.** 제어 태스크가 모터에 0이 아닌 값을 쓰는 길은 게이트의 `allow` 하나뿐이다(PID가 들어와도 같다). 게이트 규칙: NORMAL이 아니면 정지, IMU 실패·각도 NaN이면 정지, |상보 필터 각도| > 40°면 정지 래치(10° 안으로 돌아오고 요청을 뗀 뒤에만 재무장), 비상 정지 래치. 래치가 풀려도 요청(A)을 한 번 뗐다 눌러야 돈다. 게이트 로직은 PC 단위 테스트(`cd firmware/balance && pio test -e native`)로 지킨다.
- **버튼(SCRUM-365 기준):** A 짧게=화면 켜기/끄기(정지 중), A 길게(0.5초)=밸런싱 시작(토글), B=유선 모드, C 길게(1초)=네트워크 켜기/끄기. 모터가 도는 중 A·B·C 아무 버튼이나 누르면 비상 정지 래치 및 토글 해제(그 A 누름으로는 화면 토글·재시작 안 됨), C 짧게 딸깍으로 비상 정지 해제(비상 정지를 건 그 누름으로는 안 풀리며 해제 뒤에도 자동 재기동 안 됨). 제어 태스크가 100ms 넘게 멈추면 화면 태스크가 모터에 0을 쓴다.
- **조종 목표(`#drv1`, SCRUM-438)는 안전 게이트를 열거나 우회하지 못한다.** 상한 앞뒤 ±0.3 rev/s·회전 ±90 deg/s(넘으면 자름), 데드맨 300ms(명령이 끊기면 목표 0, 모터 0이 아님), 게이트가 막히거나 부팅 직후에는 중립(0,0) 명령을 받아야 다시 따른다. 원격 시작은 없다(밸런싱 시작은 A 길게뿐).
- Jira: 에픽 SCRUM-339, 계획 라벨 `plan-balancing-robot`
