# SCRUM-363 설계: 실행 중 PID 계수 변경 통로 및 그래프 기록

- **작성일**: 2026-12-08
- **관련 일감**: `SCRUM-363` (상위: `SCRUM-344`, 선행 설계: `docs/superpowers/specs/2026-11-30-wifi-streaming-design.md`, `docs/superpowers/specs/2026-12-06-telemetry-hmac-design.md`, 후속 연계: `SCRUM-364`, `SCRUM-365`, `SCRUM-367`)
- **대상 레포**:
  - 펌웨어 + 노트북 CLI: `balancing-robot-v1`
  - 수신기 + 대시보드 API·UI: `agent-job-scheduler`

---

## 1. 의도와 배경 (Intent & Why)

다음 단계인 `SCRUM-364`(사용자가 각도 PID 구현)와 `SCRUM-365`(손으로 잡고 튜닝)에서는 바퀴가 실제로 도는 상태에서 `kp`, `ki`, `kd`, `target_deg`를 수십 번 바꿔 보며 기울기·모터 출력 그래프를 대조해야 한다. 매번 펌웨어를 다시 굽는 것은 느리고, 특히 **`SCRUM-372`·`SCRUM-370` 안전 규칙상 USB가 꽂혀 있거나 유선 모드면 모터가 항상 정지**하므로 실전 튜닝은 무선(Wi-Fi) 통로가 필수다.

이번 단계는 `SCRUM-394`에서 확립한 공유 비밀키 HMAC-SHA256 인증을 양방향으로 확장해:
1. 홈서버 `/robot` 웹 대시보드(한 손으로 로봇을 잡고 그래프 보며 바로 조작)와 노트북 CLI `python tools.py tune ...` 둘 다 같은 경로로 PID 계수를 실행 중에 바꾸고,
2. 로봇의 ACK로 확정된 모든 계수 변경을 세션 DB와 그래프 타임라인에 함께 기록해 "어느 구간이 어떤 계수였는지" 복기할 수 있게 하며,
3. `SCRUM-364`에서 사용자가 바로 꺼내 쓸 안전한 `PidParams` 인터페이스를 제어 태스크(Core 1)에 제공한다.

---

## 2. 목표 / 비목표 / 절대 피할 것

### 목표 (Goals)
- **노출 파라미터 (사용자 결정):** `kp`, `ki`, `kd`, `target_deg` 4개. 프로토콜은 `key=value` 세미콜론 목록으로 설계해 추후 속도 루프(`SCRUM-367`) 계수를 깨짐 없이 추가할 수 있게 한다.
- **영속성 정책 (사용자 결정):** `set`은 **RAM에만 즉시 반영**하고(잘못된 계수로 폭주해도 전원 재시작 시 안전한 값으로 복귀), 명시적 **`save` 명령 시에만 NVS에 저장**한다. `reset`은 RAM을 안전한 기본값(`0, 0, 0, 0`)으로 되돌린다.
- **이중 조작 통로 단일화 (사용자 결정):** `/robot` 웹 UI와 노트북 CLI(`python tools.py tune ...`) 둘 다 대시보드 `/api/robot/params`를 호출해 ACK 확인·DB 기록·그래프 표시가 하나로 통일되게 한다.
- **보안·안전:** 기존 UDP `5050` 소켓을 양방향으로 재사용하되, 서버→로봇(`#cmd1`)과 로봇→서버(`#ack1`) 모두 `TELEMETRY_HMAC_KEY` / `robot_telemetry_hmac` HMAC-SHA256으로 **양쪽 fail-closed** 검증하고 `boot_id` + 단조 증가 `cmd_seq`로 재전송 공격을 차단한다.
- **그래프 기록:** `robot-telemetry.db`에 `param_events` 테이블을 추가해 `/robot` Canvas 그래프에 세로 점선·라벨 마커를 표시하고, SSE(`event: params`) 및 세션 CSV 내보내기에 함께 남긴다.
- **벤치 보조 통로 (에이전트 제안):** 펌웨어 `uiTask`에 논블로킹 시리얼 명령(`pid get / set / save / reset`)을 같은 검증 모듈로 얹어 USB 연결 벤치 확인도 지원한다.
- **PC 단위 테스트:** 펌웨어 파라미터 검증·`#cmd1`/`#ack1` 파싱·서명·시리얼 명령 파싱을 하드웨어 의존 없는 순수 C++로 구현해 `pio test -e native`와 Python `pytest`에서 골든 벡터로 교차 검증한다.

### 비목표 (Non-Goals)
- 각도 PID 제어식 자체의 구현 (`SCRUM-364`, 사용자 직접 작성). 이번 일감은 `controlTask`가 `sharedReadPidParams()`로 최신 `PidParams`를 읽을 수 있는 연결 지점까지만 마련하며, 기존 모터 동작(A 길게 데드맨 시험)은 바꾸지 않는다.
- 속도·위치 루프 계수 추가 (`SCRUM-366`~`368`).
- 네트워크를 통한 원격 모터 활성화 또는 원격 비상 정지 (`motor_safety`와 물리 버튼 규칙 유지).
- 홈서버 자동 배포·systemd 재시작(PR 머지 후 사용자 승인 시 별도 진행).

### 절대 피할 것 (Anti-Goals)
- Core 1 제어 루프(200Hz, 5ms) 지터 악화: `controlTask` 안에서 네트워크, 시리얼, NVS 쓰기, 동적 할당을 절대 수행하지 않는다.
- **모터 동작 중 NVS 플래시 쓰기:** ESP32 NVS 커밋은 양쪽 코어의 플래시 캐시를 수 ms 멈출 수 있으므로, 모터가 도는 상태(`safetyAllow || motorL != 0 || motorR != 0`)에서는 `save`를 거부(`motors_running`)한다.
- `dashboard/server.py`의 SQLite **읽기 전용(`mode=ro`) 원칙** 위반.
- 공유 비밀키(`TELEMETRY_HMAC_KEY`, `robot_telemetry_hmac`), 로봇 `remote_ip`, 서버 파일 경로, 예외 원문이 응답·로그·코드·PR에 노출되는 것.
- 기존 `#v1` 텔레메트리 포맷, 시리얼 `t=...` 상태 줄, USB 모터 차단(`SCRUM-372`), `motor_safety`(`SCRUM-362`) 규칙 변경.

---

## 3. 검토한 접근 방식 (Approaches)

| 방식 | 구조 | 트레이드오프 | 결정 |
|---|---|---|---|
| **접근 1 (채택)** | 기존 UDP `5050` 양방향(`#cmd1`/`#ack1`) + `robot_receiver` 내부 로컬 제어 HTTP(`127.0.0.1:5051`) + `param_events` 마커 | `robot_receiver`에 로컬 HTTP 스레드 1개 추가, 두 레포 변경 필요. 대신 `dashboard`의 DB 읽기 전용 원칙 유지, 추가 방화벽 개방·로봇 IP 관리 불필요, 웹/CLI 완전 통일 및 즉각적 ACK 확인 가능. | **채택 (사용자 선택)** |
| **접근 2** | 대시보드가 SQLite `param_commands` 테이블에 `INSERT`하고 수신기가 폴링 | 로컬 HTTP 포트는 없으나, `dashboard`가 DB 쓰기를 해야 해 읽기 전용 원칙이 깨지고 쓰기 경합·폴링 지연이 생김. | 기각 |
| **접근 3** | ESP32에 HTTP 서버를 띄워 대시보드·CLI가 로봇 IP로 직접 호출 | ESP32 메모리·TCP 블로킹 부담, 매번 바뀌는 로봇 DHCP IP 추적 필요, CLI 변경 이력이 홈서버 DB·그래프에 자동 기록되지 않음. | 기각 |

---

## 4. 파라미터 규격 및 안전 규칙 (`pid_params`)

### 4.1 데이터 구조와 허용 범위
펌웨어와 서버가 동일한 이름·단위·하드 상한을 공유한다. (범위는 에이전트 제안 기본값이며 펌웨어 상수로 관리.)

| 키 | C++ 필드 | 단위 | 기본값 | 허용 범위 | 설명 |
|---|---|---|---|---|---|
| `kp` | `float kp` | 출력 / deg | `0.0f` | `[0.0f, 200.0f]` | 비례 계수 |
| `ki` | `float ki` | 출력 / (deg·s) | `0.0f` | `[0.0f, 100.0f]` | 적분 계수 |
| `kd` | `float kd` | 출력 / (deg/s) | `0.0f` | `[0.0f, 50.0f]` | 미분 계수 |
| `target_deg` | `float targetDeg` | deg | `0.0f` | `[-10.0f, 10.0f]` | 목표 균형 각도(무게중심 오프셋) |

추가 메타 필드 (`PidParams` 구조체):
- `uint32_t revision`: RAM 값이 바뀔 때마다(`set`·`reset`) 1씩 증가(부팅 초기값은 `0`). `SCRUM-364`의 `controlTask`가 `revision` 변화를 보고 적분항 초기화 등 후처리를 할 수 있다.
- `bool persisted`: 현재 RAM 값이 NVS 저장본과 일치하면 `true`(NVS에서 로드 성공 또는 `save` 직후), RAM에서 변경(`set`/`reset`)했거나 저장본이 없으면 `false`.

### 4.2 검증 및 원자성 규칙
- `NaN`, `Inf`, 음수(각도 제외), 범위 초과, 알 수 없는 키, 빈 `set` 페이로드, 중복 키는 모두 거부한다.
- **`set`은 원자적 부분 갱신:** 요청에 포함된 키만 갱신하고 나머지는 현재 값을 유지한다. 요청 안의 키 중 하나라도 유효하지 않으면 **전체 명령을 거부**하고 기존 RAM 값을 1비트도 바꾸지 않는다.
- **`save` 안전 게이트:** `sharedReadControl()` 기준 `safetyAllow || motorL != 0 || motorR != 0`이면 NVS 쓰기를 거부하고 오류 코드 `motors_running`을 반환한다.
- **`reset` 동작:** RAM을 `kp=0, ki=0, kd=0, target_deg=0`으로 설정하고 `revision`을 증가시키며 `persisted=false`로 둔다(NVS는 지우지 않는다. NVS까지 0으로 덮으려면 `reset` 뒤 `save`를 실행한다).
- **부팅 시 로드:** `setup()`에서 태스크 생성 전에 NVS(네임스페이스 `"balpid"`, 버전 `1`)를 읽는다. 버전·크기·범위 검증을 통과하면 RAM에 적용(`persisted=true`), 실패·미존재면 안전한 기본값 `0`(`persisted=false`)으로 시작하고 시리얼에 1줄 로그(`pid: kp=... ki=... kd=... target_deg=... source=nvs|default`)를 남긴다.

---

## 5. 양방향 UDP 프로토콜 계약 (`#cmd1` / `#ack1`)

기존 `#v1` 텔레메트리와 동일한 UDP 소켓(수신기 포트 `5050`, 로봇 `WiFiUDP`)을 공유한다. UTF-8 텍스트, 단일 줄(`\n` 선택적 종료, 수신 시 `\r\n`·끝 `\n` 제거), 최대 `512`바이트.

### 5.1 인증 및 재전송 방지 규칙 (Fail-Closed)
- **공유 키:** `SCRUM-394`의 `TELEMETRY_HMAC_KEY` / `robot_telemetry_hmac`을 그대로 사용한다.
- **양쪽 Fail-Closed:**
  - 펌웨어는 `TELEMETRY_HMAC_KEY`가 비어 있으면 모든 `#cmd1` 패킷을 무시한다(원격 변경 비활성화).
  - 수신기는 시크릿을 읽지 못하면 명령 전송을 거부하고 HTTP `503 hmac_unconfigured`를 반환한다.
  - `#cmd1`·`#ack1` 모두 `<auth>`가 `hmac256:<64자리 소문자 hex>`이고 상수 시간 비교(`constantTimeEqual` / `hmac.compare_digest`)를 통과할 때만 처리한다.
- **세션 결속(`boot_id`) + 단조 순번(`cmd_seq`):**
  - `device_id`와 현재 부팅의 `boot_id`가 정확히 일치해야 한다(재부팅 전 패킷 재전송 무효화).
  - `cmd_seq`는 `uint32`(1부터 시작, 0 거부).
  - `cmd_seq > lastAcceptedCmdSeq`: 명령 실행 후 `lastAcceptedCmdSeq`와 직전 `(op, payload, ackStatus, ackDetail)`을 캐시하고 `#ack1` 전송.
  - `cmd_seq == lastAcceptedCmdSeq`이고 `(op, payload)`가 직전과 동일: **멱등 재전송**으로 보고 부작용(`set`/`save`/`reset` 재실행) 없이 직전 결과로 `#ack1`만 재송신(단 `t_ms`와 서명은 새로 계산).
  - `cmd_seq == lastAcceptedCmdSeq`인데 `(op, payload)`가 다르거나 `cmd_seq < lastAcceptedCmdSeq`: 조용히 드롭.
  - 수신기는 `sessions.last_cmd_seq`를 SQLite에 영속화해, 수신기 프로세스가 재시작돼도 같은 로봇 세션의 `cmd_seq`가 뒤로 가지 않게 한다.

### 5.2 명령 패킷 (`#cmd1`, 서버 → 로봇)
```text
#cmd1,<device_id>,<boot_id>,<cmd_seq>,<op>,<payload>,<auth>
```
- `op`: `get` | `set` | `save` | `reset`
- `payload`:
  - `get`, `save`, `reset`: `-`
  - `set`: 세미콜론(`;`)으로 구분된 `key=value` 1~4개(쉼표 없음, 예: `kp=12.5000;kd=0.4500`). 값은 유한 10진 실수.
- **정준 서명 입력:** `,<auth>` 앞까지 전체 UTF-8 바이트열 (`#cmd1,<device_id>,<boot_id>,<cmd_seq>,<op>,<payload>`).

### 5.3 응답 패킷 (`#ack1`, 로봇 → 서버)
```text
#ack1,<device_id>,<boot_id>,<cmd_seq>,<status>,<detail>,<t_ms>,<rev>,<persisted>,<kp>,<ki>,<kd>,<target_deg>,<auth>
```
- `status`: `ok` | `err`
- `detail`: 성공 시 `-`, 실패 시 고정 코드(`invalid_param` | `out_of_range` | `motors_running` | `nvs_error` | `unknown_op`)
- `t_ms`: 처리 시점 로봇 `millis()` (`uint32`)
- `rev`: 현재 `PidParams.revision` (`uint32`)
- `persisted`: `1` 또는 `0`
- `kp,ki,kd,target_deg`: 현재 RAM 적용값(`%.4f`, 소수점 4자리)
- **정준 서명 입력:** `,<auth>` 앞까지 전체 UTF-8 바이트열.

### 5.4 교차 검증용 골든 벡터 (테스트 전용 더미 키)
- 테스트 전용 더미 키(실제 비밀값 아님, 코드 상수명 `DUMMY_HMAC_KEY`): `"test-key-363"`
- 표본 1 (`#cmd1` `set`):
  - 정준 입력: `#cmd1,bala2-v1,a3f91c20,1,set,kp=12.5000;ki=0.1000;kd=0.4500;target_deg=-0.3000`
  - 기대 `<auth>`: `hmac256:dab3f1d743a81d0db87c5258ff45ec598397cfbd95e3450cf9da36b5a56aee20`
- 표본 2 (`#cmd1` `save`):
  - 정준 입력: `#cmd1,bala2-v1,a3f91c20,2,save,-`
  - 기대 `<auth>`: `hmac256:733c66130beb21069f29d55c937f00a33ce9cd06c84f2e03e23b44e3ac63fa59`
- 표본 3 (`#ack1` `ok`):
  - 정준 입력: `#ack1,bala2-v1,a3f91c20,1,ok,-,15200,1,0,12.5000,0.1000,0.4500,-0.3000`
  - 기대 `<auth>`: `hmac256:a6f3e36c654f6d36cc234582a08c8f2a4aa1dd5a11f4a54afe7620dc169cc154`

---

## 6. 펌웨어 및 노트북 CLI 설계 (`balancing-robot-v1`)

### 6.1 펌웨어 모듈 구성
- **순수 C++ (`[env:native]` 포함):**
  - `pid_params.{h,cpp}`: `PidParams`, 상하한 상수, `pidParamsDefault()`, `pidParamsValidate()`, `pidParamsApplySet()`.
  - `pid_protocol.{h,cpp}`: `#cmd1` 파싱·HMAC 검증, `#ack1` 조립·HMAC 서명, `PidCmdTracker`(단조 `cmd_seq`·멱등 캐시), 시리얼 한 줄 파서(`pid get`, `pid set k=v ...`, `pid save`, `pid reset`).
- **하드웨어/RTOS 계층:**
  - `pid_store.{h,cpp}`: `Preferences`(`"balpid"`, version `1`) 로드·저장(`cal_store.cpp` 패턴 준용).
  - `shared_state.{h,cpp}`: 스핀락 보호 `sharedReadPidParams()` / `sharedPublishPidParams()` 추가.
  - `pid_service.{h,cpp}`: FreeRTOS 뮤텍스로 `netTask`(UDP)와 `uiTask`(시리얼)의 파라미터 변경·NVS 저장을 직렬화하고, `sharedReadControl()`로 모터 정지 여부를 확인한 뒤 `sharedPublishPidParams()`로 Core 1에 게시.
  - `net_task.cpp`:
    - `NetState::Connected` 상태에서 매 10ms 틱마다 `udp.parsePacket()`을 논블로킹 폴링(틱당 최대 4패킷 제한으로 기아 방지).
    - `#cmd1,` 접두사 패킷을 `pid_protocol` + `pid_service`로 처리하고 `#ack1`을 `(udp.remoteIP(), udp.remotePort())`로 회신.
    - `NetStatus`에 `rxCmds`, `rxCmdInvalid`를 추가하고 1초 `net:` 로그 맨 끝에 `rx_cmd=%lu rx_inv=%lu` 덧붙임.
  - `main.cpp`:
    - `setup()`에서 `pidServiceInit()` 호출(NVS 로드 → 시리얼 1줄 요약).
    - `controlTask`에서 `const PidParams pid = sharedReadPidParams();`를 읽어 `SCRUM-364` 각도 PID가 바로 꽂힐 수 있게 연결(현 단계 모터 제어 출력 로직은 변경 없음).
    - `uiTask`에서 논블로킹 시리얼 줄 버퍼(128B 고정, 오버플로 시 해당 줄 폐기)로 `pid ...` 명령을 받아 `pid_service` 실행 후 `pid: ok ...` / `pid: err ...` 출력(USB 벤치 로그에 그대로 기록됨).

### 6.2 노트북 CLI (`tools.py` + `tools/tune.py`)
- `tools.py`의 **표준 라이브러리만 사용** 원칙을 유지한다(`urllib.request`, `json`, `argparse`).
- `TOOLS["tune"]` 추가 → `tools/tune.py` 실행(또는 모듈 호출):
  ```text
  python tools.py tune get [--url URL]
  python tools.py tune set [--kp V] [--ki V] [--kd V] [--target-deg V] [--url URL]
  python tools.py tune save [--url URL]
  python tools.py tune reset [--url URL]
  ```
- **대상 URL 우선순위 (에이전트 제안):** `--url` 인자 > `ROBOT_DASHBOARD_URL` 환경변수 > `https://dash.golony.dev` (로컬 PC 테스트 시 `--url http://127.0.0.1:8780` 지정). `dash.golony.dev`는 테일넷 IP 제한만으로 보호되며 앞단에 별도 HTTP 인증(Basic Auth·Cloudflare Access 등)이 없으므로(`kb/homeserver.md` 확인), 별도 인증 헤더 없이 표준 `urllib.request` JSON 요청으로 호출한다.
- **`get`·`set`·`save`·`reset` 모두 `POST /api/robot/params`**(`source: "cli"`, `Content-Type: application/json`)로 로봇과 실시간 왕복해 결과를 사람이 읽기 좋은 1줄 요약(`OK rev=3 kp=12.5000 ki=0.1000 kd=0.4500 target_deg=-0.3000 [RAM]`) 또는 오류 사유 + 비0 종료 코드로 출력한다. (로봇이 오프라인이면 `503 robot_offline`을 명확히 알린다.)

---

## 7. 서버 및 대시보드 설계 (`agent-job-scheduler`)

### 7.1 SQLite 스키마 확장 (`robot_telemetry/storage.py`)
기존 DB 마이그레이션 호환성을 위해 `sessions`에 `last_cmd_seq` 컬럼이 없으면 `ALTER TABLE sessions ADD COLUMN last_cmd_seq INTEGER NOT NULL DEFAULT 0`를 자동 실행하고, 새 테이블 `param_events`를 생성한다.

```sql
CREATE TABLE IF NOT EXISTS param_events (
    id INTEGER PRIMARY KEY AUTOINCREMENT,
    session_id INTEGER NOT NULL,
    recv_ts TEXT NOT NULL,
    t_ms INTEGER NOT NULL,
    cmd_seq INTEGER NOT NULL,
    rev INTEGER NOT NULL DEFAULT 0,
    action TEXT NOT NULL,      -- 'init' | 'sync' | 'set' | 'save' | 'reset'
    source TEXT NOT NULL,      -- 'web' | 'cli' | 'sync'
    kp REAL NOT NULL,
    ki REAL NOT NULL,
    kd REAL NOT NULL,
    target_deg REAL NOT NULL,
    persisted INTEGER NOT NULL DEFAULT 0,
    FOREIGN KEY (session_id) REFERENCES sessions(id) ON DELETE CASCADE
);
CREATE INDEX IF NOT EXISTS idx_param_events_session_id ON param_events(session_id, id);
```

- 기존 DB에 `param_events`가 이미 있더라도 `rev` 컬럼이 없으면 `ALTER TABLE param_events ADD COLUMN rev INTEGER NOT NULL DEFAULT 0`로 보정한다.
- 읽기 전용 함수 추가: `get_param_events(session_id, after_id=0, limit=500, db_path=None)`, `get_latest_params(session_id, db_path=None)`. (반환 dict에 `id`, `recvTs`, `tMs`, `cmdSeq`, `rev`, `action`, `source`, `persisted`, `kp`, `ki`, `kd`, `target_deg` 포함.)
- 쓰기 함수 추가(`RobotTelemetryWriter`): `allocate_cmd_seq(session_id)`, `record_param_event(...)`.

### 7.2 수신기 양방향 확장 및 로컬 제어 HTTP (`robot_telemetry/receiver.py`, `robot_receiver.py`)
- **프로토콜(`robot_telemetry/protocol.py`):** `build_command_packet(...)` (`#cmd1` 조립·서명), `parse_verified_ack(...)` (`#ack1` 파싱·HMAC fail-closed 검증) 추가.
- **활성 피어 추적:** HMAC 검증을 통과한 `#v1` 패킷을 받을 때마다 메모리에 `active_peer = (session_id, device_id, boot_id, addr, last_seen_mono)` 갱신(`5.0s` 이내 수신이면 `online=True`).
- **세션 최초 동기화:** 새 `(device_id, boot_id)` 세션이 처음 관측되고 `param_events`가 비어 있으면, 수신기가 비동기로 `get` 명령을 1회 보내 응답을 `action='init', source='sync'`로 기록한다(초기값이 NVS 로드본인지 0인지 그래프에 자동 표시).
- **신뢰성 전송:** 명령 1건씩 직렬화(`threading.Lock`)하여 전송하고, `200ms` 간격으로 최대 **3회** 전송(총 ~600ms 대기)하며 같은 `cmd_seq`를 재사용한다. 수신 루프에서 일치하는 서명된 `#ack1`을 받으면 대기 중인 요청 스레드를 즉시 깨운다.
  - `set`/`save`/`reset`이 `ok`이면 `param_events`에 기록한다. `get`은 해당 세션의 `param_events`가 비어 있으면 `action='init'`, 최신 `param_events`와 `(rev, persisted, kp, ki, kd, target_deg)`가 다르면(예: USB 시리얼로 변경된 경우) `action='sync'`로 새 행을 기록하고, 동일하면 중복 행을 쌓지 않는다.
- **로컬 제어 HTTP (`127.0.0.1:<control_port>`, 기본 `5051`):**
  - `robot_receiver.py`에 `--control-port`(기본 `5051`, `0`이면 비활성화 또는 테스트용 임시 포트 정책은 빌더 재량) 추가. **반드시 `127.0.0.1`에만 바인딩**한다.
  - `GET /params`: 초기 화면 로드·오프라인 상태 조회용. `{online, sessionId, deviceId, bootId, latest}` 반환(`latest`는 최신 `param_events` 객체 또는 `null`; 온라인이고 `latest`가 `null`이면 즉시 `get` 1회 시도).
  - `POST /params`: 실시간 로봇 왕복용(`tune get/set/save/reset` 및 웹 UI 버튼 4개 모두 사용). `{action, params?, source?}` 검증 후 로봇 왕복 실행, 결과 반환:
    - `200`: `{ok: true, sessionId, cmdSeq, action, tMs, rev, persisted, params: {kp, ki, kd, target_deg}}`
    - `400`: `{"error": "invalid_param" | "out_of_range" | "bad_request"}`
    - `409`: `{"error": "motors_running"}`
    - `502`: `{"error": "nvs_error" | "robot_error"}`
    - `503`: `{"error": "robot_offline" | "hmac_unconfigured"}`
    - `504`: `{"error": "ack_timeout"}`
  - 응답·로그에 `remote_ip`, DB 경로, 예외 원문을 절대 싣지 않는다.

### 7.3 대시보드 API·SSE·CSV 및 웹 UI (`dashboard/server.py`, `dashboard/robot_api.py`, `dashboard/static/robot.html`)
- **DB 읽기 전용 원칙 유지:** `dashboard`는 SQLite에 절대 쓰지 않는다.
- **신규/확장 엔드포인트:**
  - `GET /api/robot/sessions/<id>/params`: 지정 세션의 `param_events` 목록 조회(`mode=ro`).
  - `GET /api/robot/params`: `robot_receiver` 로컬 제어 HTTP(`ROBOT_CONTROL_URL` 환경변수 > `dashboard.local.json`의 `robotTelemetry.controlUrl` > `http://127.0.0.1:5051`)로 프록시. 수신기 미응답 시 `503 receiver_unavailable`.
  - `POST /api/robot/params`: 기존 `_check_json_post()`(`Content-Type: application/json` + `Origin == Host` 검사) 통과 후 로컬 제어 HTTP로 프록시(타임아웃 `2.0s`).
  - `GET /api/robot/stream` (SSE): 기존 `event: samples`에 더해 `param_events` 증분(`id > last_param_id`)을 `event: params`로 실시간 푸시(초기 연결 시 현재 세션의 `param_events` 전체 1회 전송).
  - `GET /api/robot/sessions/<id>/export.csv`: 기존 컬럼 뒤에 `kp,ki,kd,target_deg` 4개 컬럼을 덧붙인다. `render_session_csv`가 `param_events`를 `t_ms` 순으로 병합(carry-forward: 각 샘플 `t_ms` 시점 이하의 최신 파라미터 값, 없으면 빈 칸)해 계산하므로 추가 DB 저장 없이 CSV만으로 계수별 구간 분석이 가능하다.
- **웹 UI (`dashboard/static/robot.html`):**
  - 기존 CSP(`default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline'; connect-src 'self'`), 다크/라이트 테마, `textContent` 렌더링 원칙 준수.
  - **PID 튜닝 패널:** 온라인/오프라인 배지, `rev`·저장 상태(`RAM` / `NVS 저장됨`), `Kp`/`Ki`/`Kd`/`Target (°)` 숫자 입력(현재 적용값 표시 + 범위 안내), 버튼 4개(**적용(RAM)**, **NVS 저장**, **초기화(0)**, **새로고침**), 요청 결과 인라인 상태 메시지.
  - **그래프 마커:** 메인 각도 Canvas 그래프(`tilt`/`gyro`/`filt`) 위에 각 `param_events` 시점(`t_ms`)의 **세로 점선 + 상단 짧은 라벨**(예: `P:12 I:0 D:0.5`)을 실시간 모드와 과거 세션 재생 모드 모두에서 그린다. 아래쪽에 해당 세션의 파라미터 변경 이력 목록을 함께 표시한다.

---

## 8. 검증 계획

1. **펌웨어 PC 단위 테스트 (`pio test -d firmware/balance -e native`):**
   - `pid_params`: 기본값, 경계값, NaN/Inf/범위 초과 거부, 부분 갱신 원자성(오류 시 미변경).
   - `pid_protocol`: `#cmd1` 골든 벡터 서명 검증, 빈 키 fail-closed, `boot_id` 불일치 거부, 단조 `cmd_seq` 리플레이 차단, 동일 `cmd_seq` 멱등 ACK 재송신, `#ack1` 골든 벡터 일치, 시리얼 명령 파싱.
2. **펌웨어 타깃 빌드 (`python tools.py build balance`):**
   - `wifi_secrets.h` 유무 모두 빌드 통과, 기존 `test_motor_safety`·`test_telemetry_hmac` 회귀 통과.
3. **노트북 CLI 테스트 (`tests/test_tools.py` + `tests/test_tune.py`):**
   - HTTP 목 서버 대상으로 `get`/`set`/`save`/`reset` 인자 파싱, 오류 코드별 종료 코드, URL 우선순위 검증.
4. **서버·대시보드 테스트 (`agent-job-scheduler`, `uv run pytest -q`):**
   - `#cmd1`/`#ack1` 골든 벡터 교차 검증 및 변조·키 누락 fail-closed.
   - `param_events` 마이그레이션·저장·조회·CSV carry-forward 병합.
   - 수신기 로컬 제어 HTTP ↔ 모의 UDP 로봇 왕복(정상 ACK, 1회 유실 후 재전송 성공, 타임아웃 `504`, `motors_running` `409`, 오프라인 `503`).
   - 대시보드 `/api/robot/params` CSRF/Origin 검사·프록시·SSE `event: params`·DB 읽기 전용 유지.
5. **실기 검증 (COM4 + 로컬 PC → 사용자 승인 시 홈서버 반영):**
   - USB 벤치: 시리얼 `pid get` / `pid set` / `pid save` / `pid reset`, 재부팅 후 NVS 복원 확인.
   - 무선(배터리, NORMAL): `/robot` 웹 UI와 `python tools.py tune` 양쪽에서 `set`/`save`/`reset` 확인, 모터 방향 시험(A 길게) 중 `save` 시 `motors_running` 거부 확인, 그래프 마커·CSV 반영 확인, 200Hz 제어 주기 지터(`max_us`, `over=0`) 무영향 확인.

---

## 9. 빌더에게 맡기는 사항 (Left to the Builder)

- `robot.html` PID 패널의 세부 레이아웃, 마커 색상, 겹치는 마커 라벨 간격 조정.
- `pid_service`·`net_task` 내부 버퍼 크기(최대 패킷 512B 범위 내) 및 함수 시그니처 세부 이름.
- `robot_receiver`의 `init` 동기화 재시도 횟수(1~2회) 및 테스트용 `--control-port` 임시 포트 바인딩 세부 처리.
- `tools/tune.py`의 콘솔 출력 서식 세부 문구.
