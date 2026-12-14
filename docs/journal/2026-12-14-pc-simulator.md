# 집필노트: PC 시뮬레이터 — 펌웨어 제어 코드 그대로 PC에서 미리 굴려 보기 (`SCRUM-454`)

- 작성일: 2026-12-14
- 대상 일감: `SCRUM-454` ("PC 시뮬레이터로 밸런싱 제어 미리 실험하기", 에픽 `SCRUM-339`, 계획 `plan-balancing-robot-2`)
- 설계·계획 문서:
  - [설계 스펙](../superpowers/specs/2026-12-14-pc-simulator-design.md)
  - [구현 계획](../superpowers/plans/2026-12-14-pc-simulator.md)

---

## 1. 왜 PC 시뮬레이터를 만들었는가

바닥 실험마다 USB를 뽑고, 내려놓고, 넘어질 때 손으로 잡으며 계수를 바꾸는 일은 반복 속도가 느리다. 게다가 `SCRUM-440`(목표 속도로 앞뒤 주행)처럼 사용자가 직접 제어 로직을 고쳐 볼 단계가 다가오자, 실기에 올리기 전에 PC에서 몇 초 만에 결과를 확인하는 도구가 필요했다.

> "로봇쪽은 내가 모르는게 너무 많아" (2026-12-14)
> "a인데, b도 일감으로 등록해줘" (2026-12-14, 배치 실행형 시뮬레이터와 실시간 놀이터 `SCRUM-455` 분리 결정)

설계의 핵심 목표는 **코드 복사 없이 실제 펌웨어 제어 코드를 그대로 돌리는 것**이었다.

---

## 2. 왜 `control_step`을 펌웨어에서 빼냈는가

기존에는 `comp_filter`, `tilt`, `angle_pid`, `wheel_speed`, `speed_loop`, `motor_safety`, `drive_cmd` 같은 개별 모듈은 순수 C++이었지만, 이들을 **어떤 순서로 엮는지**는 `firmware/balance/src/main.cpp`의 `controlTask` 안에 FreeRTOS·I2C 잠금·공유 상태·텔레메트리 큐와 함께 묶여 있었다.

시뮬레이터가 제어 순서를 Python이나 별도 C++ 파일에 베껴 두면, 앞으로 `TODO(SCRUM-440)`나 `TODO(SCRUM-442)`를 수정할 때 펌웨어와 시뮬이 어긋난다.

> "1로 고고" (2026-12-14, 제어 순서를 순수 함수 `control_step`으로 분리하는 1안 선택)

이에 따라 틱 순서(IMU 읽기 → 가속도 각도 → 자이로 적분·상보 필터 → 안전 게이트 → 조종 목표 → 각도 PID → 잠금 안 모터 쓰기 → 4틱마다 엔코더 읽기 → 바퀴 속도 → 속도 루프)와 실패·리셋 처리를 `firmware/balance/src/control_step.h/.cpp`로 분리했다. 하드웨어 접근만 `ControlHw` 콜백(`readImu`, `motorIo`)으로 주입받는다.

---

## 3. 시뮬레이터 구조 (`tools/sim/`)

1. **네이티브 제어 DLL (`tools/sim/native/sim_api.cpp` → `tools/sim/build/bala_ctrl.{dll,so}`)**
   - `firmware/balance/src/`의 순수 C++ 제어 모듈들과 `control_step.cpp`를 복사 없이 그대로 MinGW-w64 `g++`(`-O2 -shared -std=gnu++17`)로 컴파일한다.
   - 소스·헤더가 라이브러리보다 새로우면 실행 시 자동 재빌드되므로, 펌웨어 제어 코드를 고친 뒤 바로 시뮬을 돌리면 반영된다.
   - Python은 추가 C 바인딩 의존성 없이 표준 라이브러리 `ctypes`(`bala_sim.native.Controller`)로 호출한다.
2. **2자유도 물리 모델 (`tools/sim/src/bala_sim/physics.py`, `tools/sim/params.json`)**
   - 바퀴 회전각 $\phi$와 몸체 기울기 $\theta$의 앞뒤 평면 2자유도 라그랑주 운동방정식을 1kHz(1ms, 4차 룽게-쿠타 RK4)로 적분한다.
   - 바퀴 지름 `4.5cm`(반지름 `0.0225m`, `실측`), 무게중심 바닥에서 약 `3cm`(축 위 `0.0075m`, `실측` 대략), 장착 오프셋 `+0.28°`(`실측`, 세션 28), 바퀴 띄움 `+150 → -350 cps`·데드존 `±120`(`실측`, 세션 21)을 반영했고, 저울 미측정 질량·관성·모터 토크 계수는 `추정` 값으로 두었다.

> "대충 중심부터 1.5CM 지점?" / "이건 중심점 말한거야" / "바닥 부터면 3CM 지점" (2026-12-14)
> "저울이 없어" (2026-12-14)

3. **센서 및 실행 루프 (`sensors.py`, `runner.py`)**
   - 1ms 물리 스텝 5번마다 200Hz 제어 틱 1번을 실행한다.
   - 가속도계는 중력뿐만 아니라 몸체의 선가속도까지 포함해 `ax, ay, az`를 생성하고, 자이로는 `-pitch_rate` 부호(`실측`)를 따른다.
   - 부팅 후 첫 틱은 `set_request(False)`로 안전 게이트를 무장(`armed=true`)시키고 둘째 틱부터 `True`를 주며, `t=0`에 중립 조종 명령 `(0, 0)`을 보내고 50ms마다 갱신한다.
4. **CLI·그래프·실측 겹쳐 보기 (`cli.py`, `plot.py`, `compare.py`, `python tools.py sim`)**
   - 텔레메트리 14열과 시뮬 전용 열을 `tools/sim/runs/` CSV로 남기고, 4칸 PNG 그래프를 그린다.
   - `--compare <CSV> [--segment <이름>]`으로 집필노트 하이라이트 CSV나 홈서버 대시보드 CSV(빈 칸·누락 열·카멜 표기 별칭 허용)를 겹쳐 그린다.

---

## 4. 추정 물리 값 기준 세 시나리오 결과 (`추정 물리 값 기준 시뮬`)

> 아래 그래프와 관찰은 저울 없이 크기·공개 자료에서 `추정`한 `tools/sim/params.json` 기준 시뮬레이션 결과다. 실측 데이터와의 정량 맞춤은 후속 일감에서 진행한다.

### 4-1. 기본 NVS 계수 제자리 서기 (`stand`)

- 명령: `python tools.py sim stand --no-show` (`kp=50, ki=1, kd=2, target_deg=2, vkp=5, vki=6`, 10초)
- 관찰 (`추정 물리 값 기준 시뮬`): 초기 기울기 `0°`, 장착 오프셋 `+0.28°`에서 `target_deg=2.0°`와의 편차(`-1.72°`) 때문에 모터 명령이 `0 → +86 → +103` 부근으로 출력되나, 정지 마찰 데드존(`±110`) 안쪽에 머물러 바퀴가 굴러가지 않고 안전 게이트가 끝까지 허용(`allow=1`)된 채 제자리에 서 있다. (실기 세션 28에서 `+0.28°` 정지 중 `mot=+96~+141`로 버티던 거동과 정성적으로 통한다.)

![stand 시나리오 시뮬 결과](img/2026-12-14-sim-stand.png)

### 4-2. `vkp=50` 한계 진동 및 세션 28 실측 겹쳐 보기 (`vkp50`)

- 명령: `python tools.py sim vkp50 --compare docs/journal/data/2026-12-12-speed-loop-tuning-session28-highlights.csv --segment vkp50_limit_cycle --no-show` (`vkp=50, vki=0`, `t=2.0s`에 `0.15 N`·`0.1s` 약한 밀기, 20초)
- 관찰:
  - `추정 물리 값 기준 시뮬`: 밀림 직후 속도 루프 보정 각도 `tilt_offset`이 즉시 `±6.0°` 상한까지 포화되면서 뱅뱅 제어처럼 진폭이 감쇠하지 않는 한계 진동(`true_pitch ≈ -2.4° ~ +6.2°`, 바퀴 속도 `-78 ~ +260 cps`, 20초 종료 시점까지 지속)이 재현되었다.
  - `실측` 겹쳐 보기(`vkp50_limit_cycle`): 실측 역시 1초당 약 1주기 안팎의 지속적인 한계 진동(`filt ≈ -6.5° ~ +10.2°`, 모터 `±520`)을 보인다. 추정 관성·모터 계수 차이로 실측 진폭이 시뮬보다 더 크며, 이 정량 차이는 후속 맞춤 일감에서 조율한다.

![vkp50 시나리오 및 실측 겹쳐 보기](img/2026-12-14-sim-vkp50.png)

### 4-3. 속도 루프 끔 + 밀기 폭주 (`vkp0-push`)

- 명령: `python tools.py sim vkp0-push --no-show` (`vkp=0, vki=0`, `t=2.0s`에 `0.45 N`·`0.1s` 밀기, 10초)
- 관찰 (`추정 물리 값 기준 시뮬`): `t=2.0s`에 앞으로 밀리자 속도 브레이크(`vkp`)가 없어 바퀴 속도가 계속 가속하다가 모터가 `-600`에 포화되고, `t ≈ 5.8s`에 필터 각도가 `40°`를 넘어 안전 게이트(`safety=tilt`, `allow=0`)가 래치되어 모터가 0으로 차단된다. 이후 몸체는 바닥 각도 `80°`에 닿아 멈추고, 시뮬 끝(10초)까지 `NaN` 없이 기록이 이어진다.

![vkp0-push 시나리오 시뮬 결과](img/2026-12-14-sim-vkp0-push.png)

---

## 5. 세션 28 하이라이트 CSV 기록 메모 (`실측`)

- 세션 28 집필노트(`2026-12-12-speed-loop-tuning.md`) 본문에서는 폭주 대조군을 `vkp=0.0`으로 기술했으나, 실제 [하이라이트 CSV](data/2026-12-12-speed-loop-tuning-session28-highlights.csv)의 `vkp0_runaway` 구간 계수 열(`kp,ki,kd,target_deg,vkp,vki`)에는 **`vkp=1.0, vki=0.0`**이 기록되어 있다(`실측` — Run #1 도중 45.06s에 `vkp=1.0`으로 변경된 뒤 60.0s~65.8s 구간이 잘린 것).
- 따라서 시뮬레이터의 완료 기준 시나리오 `vkp0-push`는 이름대로 `vkp=0.0`을 기본값으로 쓰고, `--compare ... --segment vkp0_runaway`로 실측과 겹쳐 볼 때는 CSV에 적힌 `vkp=1.0`을 그대로 따른다.

---

## 6. 다음 단계

- 사용자 실기 바닥 세우기 확인 후 `SCRUM-454` PR 머지.
- 후속 일감:
  - 실측 데이터(`vkp50_limit_cycle`, `vkp3_double_push_brake`)와 겹쳐 보며 `params.json`의 무게중심 높이·관성·모터 계수를 실기와 더 가깝게 맞추기.
  - `SCRUM-455`: 같은 `bala_ctrl` 라이브러리·물리 코어 위에 실시간 화면·키 입력·슬라이더 놀이터 얹기.
  - `SCRUM-440`: `control_step.cpp`의 `TODO(SCRUM-440)` 자리를 수정해 목표 속도 주행 구현 및 시뮬로 사전 검증.
