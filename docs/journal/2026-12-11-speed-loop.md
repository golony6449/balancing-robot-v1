# 집필노트: 속도 루프(캐스케이드 PID)로 목표 각도 조정하기 (`SCRUM-367`)

- 작성일: 2026-12-11
- 대상 일감: `SCRUM-367` (상위 `SCRUM-345` 속도·위치 루프를 더해 혼자 서기, 에픽 `SCRUM-339`)
- 관련 PR:
  - 펌웨어·CLI: `balancing-robot-v1` PR #24 (`speed_loop`, `pid_params`/`pid_protocol`/`pid_store`, `tools/tune.py`)
  - 서버·대시보드: `agent-job-scheduler` PR #115 (`robot_telemetry`, `dashboard/robot_api.py`, `robot.html`)
- 구현·리뷰: DeepSeek 주니어(양쪽 레포 병렬 실행, `$0.0834` + `$0.0804`) + Qwen 1회차 `pass`(`$0.0360` + `$0.0449`, 지적 0건)

---

## 1. 왜 속도 루프가 필요했는가

`SCRUM-365`에서 각도 PID(`kp=50, ki=1, kd=2, target_deg=2.0`)만으로 **152.54초** 제자리 버티기에 성공했지만(`실측`, Session 21), 손으로 살짝 밀면 로봇이 넘어지지 않으려 계속 앞으로 가속하다가 모터 상한(`600`)과 40° 틸트 락에 부딪혀 쓰러졌다.

설계 과정에서 "캐스케이드(Cascade) 제어"라는 용어가 나오자 사용자가 바로 물었다.

> "캐스케이드 제어? 이게 뭐야?"

### 웹 개발자 비유: 관리자(바깥 루프)와 실무자(안쪽 루프)
- **안쪽 루프(200Hz 각도 PID = 실무자):** 초당 200번 "지금 주어진 목표 각도(`effectiveTargetDeg`)만 사수해!"에만 집중한다. 자기가 방 끝으로 달려가고 있는지는 모른다.
- **바깥쪽 루프(50Hz 속도·위치 PI = 관리자):** 초당 50번 엔코더 속도(`wheelSpeedCps`)를 보며 판단한다. 모터를 직접 잡지 않고(직접 빼면 안쪽 루프와 싸워 바로 넘어진다), **"목표 각도를 뒤로 `-1.5°`만 살짝 눕혀 줘"**라고 목표값만 조정해 준다.

이 설명을 듣자 사용자가 즉시 원인을 짚었다.

> "아아 목표각도가 안 움직이면 계속 가속만 하다가, 리니어 모터 한계(또는 우리가 지정한 한계치 600)에 다다르면 더 가속을 못하니 넘어가고 있는데, 이걸 목표각도를 다른루프가 센서들을 보면서 동적으로 조절해서 완화한다는 거구나"

그리고 곧바로 제어공학에서 가장 핵심적인 물리 질문으로 이어졌다.

> "근데 궁금한게. 감속하면 관성때문에 앞으로 더 기울어지는거 아냐?"

### 버스 급브레이크와 역응답(Inverse Response)
- 버스가 앞으로 달리다가 브레이크를 밟으면(감속하면) 승객(로봇 몸통)은 관성 때문에 **앞으로** 쏠린다(`문헌 기반`).
- 그래서 손잡이 없이 서서 브레이크를 버티려면 **감속하기 전에 미리 몸을 뒤로 기대야** 한다. 뒤로 당기는 중력과 감속 시 앞으로 미는 관성력이 정확히 상쇄되는 각도가 바로 음수 `tiltOffsetDeg`다.
- 실제로는 안쪽 각도 PID가 뒤로 간 목표 각도를 맞추기 위해 **순간적으로 바퀴를 앞으로 톡 더 가속해 몸통을 뒤로 눕힌 뒤**, 그때부터 부드럽게 감속·정지한다(제어공학의 **비최소위상 역응답**).

> "아 급 가속으로 반대로 눕는다!"
> "오호 신기해"

이 특성 때문에 속도 루프 보정각에는 반드시 안전한 상한(`±6.0°`)을 두고, 튜닝도 작은 `vkp`(`0.5 ~ 2.0`)부터 조심스럽게 올려야 한다.

---

## 2. 설계 결정과 안전·하위 호환 포인트

1. **좌표·부호 검산 (`실측` 기반)**
   - `filterDeg`: 앞 `+`, 뒤 `-` / `wheelSpeedCps`: 앞 `+`, 뒤 `-` (한 바퀴 ≈ 370~390 카운트 → `380.0 counts/rev`로 정규화해 `speedRps` [바퀴/초] 사용).
   - 앞으로 굴러갈 때(`speedRps > 0`) 목표 각도를 뒤(`-`)로 눕혀야 하므로:
     ```cpp
     tiltOffsetDeg = clamp(-(vkp * speedRps + vki * posRev), -6.0f, +6.0f);
     effectiveTargetDeg = pid.targetDeg + tiltOffsetDeg;
     ```
   - `vkp=0, vki=0`(기본값)이면 `tiltOffsetDeg == 0`이 되어 `SCRUM-365`에서 검증된 `50/1/2/2` 동작과 1비트도 달라지지 않는다.
2. **안전 게이트 연동 (`!safetyOut.allow`)**
   - 정지·비상정지·틸트락·USB 연결 중에는 매 틱 `speedLoopReset()`과 `tiltOffsetDeg = 0`을 호출해, 손으로 들고 옮기는 동안 바퀴가 굴러도 위치 적분(`posRev`)이 쌓여 재개 시 튀는 사고를 원천 차단했다.
   - 적분항에는 `vki <= 0` 즉시 소거 및 포화 시 조건부 적분 안티와인드업을 넣었다.
3. **무중단 하위 호환 (배포 순서 무관)**
   - **NVS (`balpid`)**: 기존 `ver=1`(4개 float, `50/1/2/2`)을 그대로 읽어 `vkp=0, vki=0`으로 채워 로드하고, 새로 저장할 때만 `ver=2`(6개 float)로 쓴다.
   - **UDP `#ack1`**: 펌웨어는 16필드(`...target_deg,vkp,vki,auth`)로 보내고, 서버 `parse_verified_ack()`는 구 14필드와 신 16필드 모두 수락한다(HMAC 정준 문자열은 마지막 `,auth` 직전 전체 기준이라 보안 강도 동일).
   - **SQLite `param_events`**: 기존 DB에 `vkp`, `vki` 컬럼이 없으면 `_ensure_schema()`에서 `ALTER TABLE ... ADD COLUMN ... REAL NOT NULL DEFAULT 0.0`으로 무중단 마이그레이션하고, 읽기 전용(`mode=ro`) 조회도 구 DB에서 예외 없이 `0.0`을 반환한다.

---

## 3. 검증 및 실기·무선 E2E 실측 결과

- **단위 테스트·빌드 (`실측`)**:
  - 펌웨어 PC 테스트(`pio test -d firmware/balance -e native`): `test_speed_loop` 포함 전체 통과.
  - CLI 테스트(`tests/test_tune.py`): `13/13 OK`.
  - 서버·대시보드 테스트(`uv run pytest` 5개 파일): 전체 통과.
  - 양쪽 PR 모두 Qwen(`qwen3.8-flash`, `qwen3.7-plus`) 1회차 `pass`, 지적 0건, 계획 외 변경 파일 0건.
- **홈서버 반영 (`실측`)**:
  - `agent-job-scheduler` PR #115 머지(`aa54270`) 후 홈서버 `agent-dashboard`·`agent-robot-telemetry` 재시작 완료(`23:39:02 active`, 경고/오류 0건).
  - `/robot` 페이지에 `pid-vkp`·`pid-vki` 입력란과 `/api/robot/params` 6키 응답 확인.
  - 참고: 기존 `repo_sync` 자동 반영에서 `agent-dashboard`는 자동 재시작되었지만 `agent-robot-telemetry`는 재시작되지 않는 기존 버그가 남아 있어 수동 재시작으로 반영했다.
- **실기 굽기·시리얼·무선 E2E (`실측`, `COM4`)**:
  - 굽기 `SUCCESS`, 부팅 직후 기존 NVS `ver=1` 값 무손실 로드 확인:
    ```text
    pid: kp=50.0000 ki=1.0000 kd=2.0000 target_deg=2.0000 vkp=0.0000 vki=0.0000 source=nvs
    ```
  - 200Hz 제어 지터 `over=0`, 상태 줄 끝 `spd_raw=0.0 spd=0.0 tilt_off=0.00` 정상 출력.
  - PC CLI(`tools/tune.py`) → `https://dash.golony.dev` → 홈서버 → ESP32 LAN UDP 왕복 검증:
    - `tune.py get` → `OK rev=0 kp=50.0000 ki=1.0000 kd=2.0000 target_deg=2.0000 vkp=0.0000 vki=0.0000 [NVS]`
    - `tune.py set --vkp 2.0 --vki 0.5` → `OK rev=1 ... vkp=2.0000 vki=0.5000 [RAM]`
    - `tune.py set --vkp 0.0 --vki 0.0` → `OK rev=2 ... vkp=0.0000 vki=0.0000 [RAM]` (안전 기본값 원복)

---

## 4. 다음 단계 (`SCRUM-368`)

이제 바닥에 로봇을 내려놓고 `vkp`를 작게(`0.5 ~ 2.0`) 올리며 손으로 밀었을 때 브레이크를 걸고 멈추는지, 이어서 `vki`를 더해 밀려난 자리로 스스로 복귀하는지 실전 튜닝을 진행한다.
