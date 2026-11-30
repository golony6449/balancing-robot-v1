# SCRUM-343 설계: 센서 데이터 Wi-Fi UDP 스트리밍 및 홈서버 시각화

- **작성일**: 2026-11-30
- **관련 일감**: `SCRUM-343` (하위: `SCRUM-356` 완료, `SCRUM-357`, `SCRUM-358`, `SCRUM-359`, `SCRUM-360`)
- **대상 레포**:
  - 펌웨어 (`SCRUM-357`, `SCRUM-360`): `balancing-robot-v1`
  - 수신기·저장·그래프 (`SCRUM-358`, `SCRUM-359`): `agent-job-scheduler`

---

## 1. 의도와 배경 (Intent & Why)

5~6단계(모터 제어·각도 PID·속도/위치 루프)로 넘어가면 USB 선을 꽂은 채로 로봇을 세우고 튜닝할 수 없다. 선 없이 로봇이 움직이는 동안의 자세(`tilt`, `gyro`, `filt`), 각속도(`gx`), 제어 주기 지터(`jitter_max_us`), 향후 엔코더·모터 출력을 실시간으로 보고 세션별로 재생할 수 있는 텔레메트리 파이프라인이 필요하다.

동시에 이 단계는 **ESP32에서 Wi-Fi 스택(Core 0)을 켰을 때 실시간 제어 루프(Core 1, 200Hz)의 지터가 실제로 어떻게 변하는지**를 숫자로 확인하고, 네트워크 장애·백프레셔를 제어 루프로부터 완전히 격리하는 패턴을 익히는 학습 단계다.

---

## 2. 목표 / 비목표 / 절대 피할 것

### 목표 (Goals)
- 200Hz 제어 루프에서 4틱마다 1샘플(**50Hz**)을 추출해 **5샘플 배치(100ms, 10pkt/s)**로 집 안 LAN의 홈서버로 UDP 전송한다.
- Core 1 제어 태스크는 네트워크 상태를 전혀 알지 못하며, 논블로킹 링 버퍼(Drop-Oldest)에 샘플을 넣기만 한다.
- `agent-job-scheduler`에 **별도 수신 프로세스(`robot_receiver.py`)**를 두어 UDP 패킷을 받아 SQLite WAL에 저장하고, 기존 읽기 전용 대시보드(`run_dashboard.py`)의 `/robot` 화면에서 실시간·과거 세션 그래프를 본다.
- `SCRUM-360`에서 4가지 네트워크 상태(Wi-Fi OFF / 재연결 시도 / 정상 UDP / 수신기 다운)의 제어 주기 지터를 실측해 비교한다.

### 비목표 (Non-Goals, 이번 단계에서 하지 않음)
- **외부망(`hooks.golony.dev` 등) HTTPS 전송**: 이번 단계는 집 안 LAN UDP만 다룬다.
- **HMAC-SHA256 서명 생성·검증**: 패킷 헤더에 `<auth>` 자리만 예약(`-`)해 두고, 실제 비밀키 서명·검증은 후속 Jira 일감으로 분리한다.
- **원격 PID 파라미터 변경(서버→로봇 양방향 채널)**: 5단계(`SCRUM-344`)에서 다룬다.
- **홈서버 설치·방화벽·서비스 기동**: 로컬 PC에서 E2E 검증을 끝낸 뒤, 사용자의 별도 지시가 있을 때만 홈서버에 반영한다.

### 절대 피할 것 (Anti-Goals)
- Wi-Fi 끊김, 공유기 부재, 수신기 중단, 큐 포화가 Core 1 제어 주기(5ms)를 막거나 리셋을 유발하는 것.
- 공개 레포(`balancing-robot-v1`)에 Wi-Fi SSID·비밀번호·홈서버 LAN IP가 커밋되는 것.
- `CLAUDE.md` USB 안전 규칙(USB 연결·만충 시 모터 차단, `BtnB` 유선 모드)이나 기존 시리얼 `t=...` 상태 줄 형식을 깨뜨리는 것.
- `agent-job-scheduler`의 기존 차량 `telemetry` 수집기(`/api/status` 내 `telemetry` 소스)나 기존 대시보드 페이지와 경로·DB가 충돌하는 것.

---

## 3. 검토한 접근 방식 (Approaches)

| 결정 영역 | 검토한 선택지 | 채택 | 이유 및 트레이드오프 |
|---|---|---|---|
| **전송 경로** | 1) 집 안 LAN UDP<br>2) `hooks.golony.dev` HTTPS | **1) LAN UDP** | Cloudflare 터널은 HTTP(TCP) 전용이라 UDP 불가. `hooks.golony.dev`는 GitHub 웹훅 전용 격리 규칙(`kb/homeserver.md`). ESP32에서 초당 10회 TLS는 RAM·블로킹 부담이 큼. |
| **패킷 형식** | 1) 텍스트 CSV 배치<br>2) 바이너리 `struct`<br>3) JSON 배치 | **1) 텍스트 CSV 배치** | 5샘플 합쳐 ~310B(MTU 1472B 이내, 단편화 없음). `nc`/로그로 육안 디버깅·확장 용이. 포맷팅은 Core 0에서만 수행해 Core 1 영향 0. |
| **Wi-Fi 설정** | 1) gitignore된 `wifi_secrets.h`<br>2) 시리얼 입력 → NVS | **1) `wifi_secrets.h`** | 단순하고 실수 여지 적음. `__has_include("wifi_secrets.h")` 폴백으로 시크릿 없는 환경에서도 빌드 통과. |
| **인증 시점** | 1) 343에 HMAC 바로 구현<br>2) 헤더 자리만 예약 후속 분리 | **2) 헤더 자리 예약** | 343 범위를 스트리밍·지터 격리에 집중. 헤더 `<auth>` 필드를 미리 고정해 후속 인증 추가 시 하위 호환 유지. |
| **서버 수신기 배치** | A) `run_dashboard.py` 내 데몬 스레드<br>B) 별도 상시 프로세스 + SQLite WAL 공유 | **B) 별도 프로세스** | 사용자 선택. `agent-job-scheduler`의 읽기 전용 대시보드 철학(`agent-webhook`, `sysmetrics`, `events.db`)과 일관되며, 대시보드 재시작 시에도 패킷 수신이 끊기지 않음. (트레이드오프: 로컬 테스트 시 프로세스 2개 기동, 홈서버에 systemd 유닛 1개 추가) |

---

## 4. 공통 프로토콜 계약 (v1)

두 레포(`balancing-robot-v1`, `agent-job-scheduler`)가 공유하는 유일한 계약이다.

### 4.1 전송 규격
- **프로토콜**: UDP over IPv4 (LAN)
- **기본 포트**: `5050` (양쪽 모두 설정으로 변경 가능)
- **인코딩**: UTF-8 텍스트, 줄바꿈 `\n`, 패킷 최대 길이 1024바이트(실측 예상 ~310바이트)
- **전송 주기**: 50Hz 샘플링(200Hz 제어의 1/4) × 5샘플 배치 = **100ms마다 1패킷(10pkt/s)**

### 4.2 패킷 포맷
첫 줄은 헤더, 이후 1~5줄은 샘플이다.

```text
#v1,<device_id>,<boot_id>,<pkt_seq>,<auth>
<t_ms>,<mode>,<tilt>,<gyro>,<filt>,<gx>,<bat>,<jitter_max_us>,<enc_l>,<enc_r>,<motor_l>,<motor_r>
```

예시:
```text
#v1,bala2-v1,a3f91c20,42,-
12050,N,-1.23,-1.10,-1.18,0.45,100,5002,0,0,0,0
12070,N,-1.21,-1.08,-1.17,0.32,100,5002,0,0,0,0
12090,N,-1.19,-1.07,-1.16,0.20,100,5002,0,0,0,0
12110,N,-1.20,-1.08,-1.16,-0.15,100,5002,0,0,0,0
12130,N,-1.22,-1.10,-1.17,-0.30,100,5002,0,0,0,0
```

### 4.3 필드 규칙

| 위치 | 필드 | 타입·규칙 | 설명 |
|---|---|---|---|
| 헤더 1 | `#v1` | 고정 문자열 | 프로토콜 버전. 다른 버전은 서버가 드롭 |
| 헤더 2 | `device_id` | `[A-Za-z0-9_-]{1,32}` | 로봇 식별자(예: `bala2-v1`, 향후 `bala2-v2` 구분) |
| 헤더 3 | `boot_id` | `[0-9a-f]{8}` | 부팅마다 `esp_random()`으로 생성. `(device_id, boot_id)`가 세션 키 |
| 헤더 4 | `pkt_seq` | `uint32` (0부터 +1) | 패킷 순번. 서버가 유실 수(`lost`) 계산에 사용 |
| 헤더 5 | `auth` | 문자열 (v1 기본 `-`) | 후속 일감의 `hmac256:<hex>` 서명 예약 자리 |
| 샘플 1 | `t_ms` | `uint32` | 로봇 부팅 후 `millis()` |
| 샘플 2 | `mode` | `N` \| `C` \| `W` | `Normal` / `Charging` / `Wired` |
| 샘플 3~6 | `tilt`, `gyro`, `filt`, `gx` | `float` (`%.2f`) 또는 `nan` | 가속도 각도, 자이로 각도, 상보 필터 각도, X축 각속도(deg/s) |
| 샘플 7 | `bat` | `int` (0~100) | 배터리 잔량(%) |
| 샘플 8 | `jitter_max_us` | `uint32` | 직전 완료된 1초 지터 윈도우의 최대 주기(µs), 초기 `0` |
| 샘플 9~12 | `enc_l`, `enc_r`, `motor_l`, `motor_r` | `int32` | 5~6단계 예약 슬롯(현재 `0` 고정) |

### 4.4 패킷 유실 및 오류 처리 규칙
- 서버는 세션별 `last_pkt_seq`를 추적한다. 새 패킷의 `pkt_seq > last_pkt_seq + 1`이면 `pkt_seq - last_pkt_seq - 1`을 `packets_lost`에 더한다. `pkt_seq <= last_pkt_seq`(중복·역전)는 유실로 세지 않고 `samples`에는 기록하되 카운터가 음수가 되지 않게 한다.
- 버전 불일치, 컬럼 개수 불일치, 숫자 파싱 실패, 제어문자·길이 초과 패킷은 즉시 드롭하고 `invalid_packets`만 증가시킨다(예외 미전파, 수신기 무중단).

---

## 5. 펌웨어 설계 (`balancing-robot-v1`, `SCRUM-357` · `SCRUM-360`)

### 5.1 코어·태스크 구조
```text
Core 1 (우선순위 +3)
  controlTask (200Hz, 5ms 고정)
    ├─ IMU 읽기 (I2C 잠금) → 각도·상보 필터 → 모터 정지
    ├─ sharedPublishControl(snap)
    └─ 4틱마다(50Hz): telemetryPush(sample)  ← 논블로킹 링 버퍼(64슬롯, Drop-Oldest)

Core 0 (우선순위 +1)
  uiTask (50Hz, 20ms)
    ├─ 버튼 A(화면), B(유선 모드), C(스트리밍 ON/OFF)
    ├─ 배터리/USB 전원 상태 읽기 → sharedMeta 갱신 (mode, bat, jitterMaxUs)
    ├─ 시리얼 상태 줄(`t=...`), 1초 `jitter:` 줄, 1초 `net:` 줄 출력
    └─ 화면(M5Canvas) 그리기 (Wi-Fi/전송 상태 1줄 포함)

  netTask (우선순위 +1, 스택 6144B)
    ├─ 스트리밍 ON/OFF 및 Wi-Fi 비동기 상태 머신 (Disabled / Connecting / Connected / Backoff)
    ├─ 링 버퍼에서 샘플 pop → 5개 모이거나 120ms 경과 시 텍스트 배치 조립
    └─ WiFiUDP로 전송 (연결 안 됐으면 샘플 비우고 통계만 갱신, 절대 Core 1 차단 안 함)
```

### 5.2 핵심 격리 설계
- **링 버퍼 (`telemetry_queue.{h,cpp}`)**:
  - 고정 크기 64슬롯(50Hz 기준 1.28초치, RAM ~3KB). 동적 할당(`malloc`/`String`) 없음.
  - ESP32 `portMUX_TYPE` 스핀락(`portENTER_CRITICAL`/`portEXIT_CRITICAL`)으로 헤드·테일 복사만 수 µs 안에 끝낸다.
  - 가득 찬 상태에서 `push`가 오면 가장 오래된 슬롯을 덮어쓰고 `droppedCount`를 1 증가시킨다(Backpressure: Drop-Oldest).
- **메타데이터 전달 (`shared_state`)**:
  - `controlTask`가 샘플을 만들 때 필요한 `mode`, `batteryLevel`, `lastJitterMaxUs`는 `uiTask`가 갱신해 둔 가벼운 공유 구조체(`UiMeta`)에서 스핀락으로 읽어 온다. Core 1이 I2C나 긴 뮤텍스를 기다리지 않는다.
- **Wi-Fi 비동기 상태 머신 (`net_task.{h,cpp}`)**:
  - `WiFi.persistent(false)`로 매 부팅 플래시 쓰기를 막는다.
  - `WiFi.setAutoReconnect(false)`로 드라이버 내부 무작위 재연결을 끄고, `netTask`가 직접 지수 백오프(2초 → 4초 → 8초 → 최대 15초)로 연결을 시도한다.
  - `WiFi.setSleep(false)`로 모뎀 슬립에 의한 패킷 지연·주기적 깨어남을 방지한다.
  - `BtnC`로 스트리밍을 OFF하면 `WiFi.disconnect(true)` + `WiFi.mode(WIFI_OFF)`로 RF를 완전히 꺼서 `SCRUM-360` 기준선(Wi-Fi OFF)을 버튼 하나로 바로 비교할 수 있게 한다.
  - 부팅 시 기본값은 `WIFI_SSID`와 `TELEMETRY_HOST`가 비어 있지 않으면 스트리밍 ON, 비어 있으면 OFF로 둔다. 유선 모드(`BtnB`)와 충전 모드(`CHARGING`)에서도 스트리밍 ON이면 평소대로 전송한다(`mode`가 `W`/`C`로 기록되며 모터는 계속 정지).
- **시크릿 관리 (공개 레포 보호)**:
  - `.gitignore`에 `firmware/balance/src/wifi_secrets.h` 추가.
  - `firmware/balance/src/wifi_secrets.example.h`만 커밋(매크로: `WIFI_SSID`, `WIFI_PASSWORD`, `TELEMETRY_HOST`, `TELEMETRY_PORT`, `TELEMETRY_DEVICE_ID`).
  - `net_task.cpp`는 `#if __has_include("wifi_secrets.h")`로 분기해, 파일이 없으면 빈 SSID(스트리밍 비활성화)로 문제없이 컴파일되게 한다.
- **시리얼 로그 호환성**:
  - 기존 `t=... filt=...` 상태 줄과 `jitter: n=...` 줄은 형식을 그대로 유지한다.
  - 1초마다 별도 `net:` 줄을 출력한다:
    `net: enabled=%d state=%s rssi=%d tx_pkt=%lu drop=%lu q=%u`

---

## 6. 서버 설계 (`agent-job-scheduler`, `SCRUM-358` · `SCRUM-359`)

기존 차량용 `telemetry` 수집기와 겹치지 않도록 **`robot_telemetry/`**, **`robot_receiver.py`**, **`/robot`**, **`/api/robot/...`** 이름을 사용한다. 외부 패키지 없이 Python 표준 라이브러리(`socket`, `sqlite3`, `http.server`, `threading`)만 사용한다.

### 6.1 별도 UDP 수신 서비스 (`SCRUM-358`)
- **패키지 구성**:
  - `robot_telemetry/protocol.py`: v1 패킷 파서·검증기(순수 함수).
  - `robot_telemetry/storage.py`: SQLite WAL 저장소(`data/robot-telemetry.db`). 경로 우선순위는 `ROBOT_TELEMETRY_DB` 환경변수 > `dashboard.local.json`의 `robotTelemetry.dbPath` > `<repo>/data/robot-telemetry.db`. `storage/events.py`와 동일하게 `journal_mode=WAL`, `busy_timeout=5000`, `synchronous=NORMAL` 적용.
  - `robot_telemetry/receiver.py` + 진입점 `robot_receiver.py`:
    - CLI: `python robot_receiver.py [--host 0.0.0.0] [--port 5050] [--db 경로] [--flush-ms 200]`
    - `logutil.setup_logging("robot_receiver")` + `install_excepthook()` 준수.
    - UDP 소켓(`timeout=0.1s`)에서 패킷을 받아 파싱한 뒤, 메모리 버퍼에 모았다가 **200ms마다(또는 50샘플마다)** 단일 SQLite 트랜잭션으로 `executemany` 일괄 저장 + `receiver_status` 갱신.
    - `SIGINT`/`SIGTERM` 수신 시 잔여 버퍼를 flush하고 종료.
    - `services.json`에 `robot-telemetry` 항목 추가(홈서버 등록·시작은 사용자 지시 시에만 수행).
- **SQLite 스키마**:
  - `sessions`: `id INTEGER PK`, `device_id TEXT`, `boot_id TEXT`, `started_at TEXT`, `last_seen_at TEXT`, `remote_ip TEXT`, `packets_received INTEGER`, `packets_lost INTEGER`, `samples_received INTEGER`, `last_pkt_seq INTEGER`, `UNIQUE(device_id, boot_id)`
  - `samples`: `id INTEGER PK AUTOINCREMENT`, `session_id INTEGER FK`, `recv_ts REAL`, `t_ms INTEGER`, `mode TEXT`, `tilt REAL`, `gyro REAL`, `filt REAL`, `gx REAL`, `bat INTEGER`, `jitter_max_us INTEGER`, `enc_l INTEGER`, `enc_r INTEGER`, `motor_l INTEGER`, `motor_r INTEGER` + 인덱스 `(session_id, id)`
  - `receiver_status`: 단일 행(`id=1`) — `updated_at`, `bind_host`, `bind_port`, `total_packets`, `invalid_packets`, `active_session_id`
- **보관 정책**: 설정 가능한 최대 세션 수(기본 100개) 또는 최대 보관 일수(기본 30일) 초과 시 가장 오래된 세션부터 주기적으로 정리.

### 6.2 대시보드 연동 및 웹 그래프 (`SCRUM-359`)
`dashboard/server.py`는 DB를 **읽기 전용**으로만 열어 기존 대시보드 원칙을 지킨다. DB 파일이 아직 없거나 수신기가 꺼져 있어도 예외를 내지 않고 빈 목록·`not_running` 상태로 응답한다. API 응답에는 `remote_ip`·파일 경로·예외 원문을 싣지 않는다.

| 메서드·경로 | 동작 |
|---|---|
| `GET /robot` | 로봇 텔레메트리 그래프 페이지(`dashboard/static/robot.html`) |
| `GET /api/robot/status` | 수신기 heartbeat(`updated_at`, 생존 여부, 총 패킷/오류 패킷) + 최근 활성 세션 요약 |
| `GET /api/robot/sessions?limit=50` | 세션 목록(최신순: `id`, `device_id`, `boot_id`, 시작/종료 시각, 샘플 수, 유실 수) |
| `GET /api/robot/sessions/<id>/samples?after_id=0&limit=2000` | 지정 세션의 샘플 목록(JSON 배열) |
| `GET /api/robot/sessions/<id>/export.csv` | 지정 세션 CSV 다운로드 |
| `GET /api/robot/stream?session_id=<id\|latest>` | SSE 실시간 스트림(200ms마다 `id > last_id` 증분 조회해 `event: samples` 전송, 15초 heartbeat) |

- **화면 (`dashboard/static/robot.html`)**:
  - 기존 대시보드 CSP(`default-src 'none'; style-src 'unsafe-inline'; script-src 'unsafe-inline'; connect-src 'self'`)와 다크/라이트 테마 준수. 외부 CDN 없음. 모든 텍스트는 `textContent`로 렌더링.
  - **상단 요약 바**: 수신기 상태, 기기·세션(`boot_id`), 실시간 수신 속도(Hz), 패킷 유실률, 배터리(%), 모드(`NORMAL`/`CHARGING`/`WIRED`).
  - **모드 전환**: 실시간 스트림(SSE) ↔ 과거 세션 재생(세션 선택 드롭다운 + 구간 확대/이동 + CSV 내보내기).
  - **메인 Canvas 2D 그래프**: `tilt` / `gyro` / `filt` 3개 시계열(시리즈별 ON/OFF 체크박스, 실시간 10초 슬라이딩 윈도우).
  - **보조 Canvas 2D 그래프**: `jitter_max_us`(µs) + `gx`(deg/s) — 전송 중 제어 주기 지터 변동을 즉시 관찰.
  - `home.html` 서비스 인덱스(또는 상단 메뉴)에 `/robot` 진입 링크 추가.

---

## 7. 검증 및 지터 실측 계획 (`SCRUM-360`)

1. **서버 단위 테스트 (`agent-job-scheduler`, `pytest`)**:
   - v1 프로토콜 파서(정상, `nan`, 잘못된 버전/컬럼/범위, 패킷 유실 계산).
   - SQLite WAL 동시 쓰기(`receiver`) + 읽기(`API`/`SSE`) 통합 테스트.
   - HTTP/SSE 엔드포인트 및 CSV 내보내기 테스트.
2. **로컬 PC E2E 검증 (홈서버 반영 전)**:
   - Windows PC에서 `python robot_receiver.py --host 0.0.0.0 --port 5050` + `python run_dashboard.py` 실행.
   - `firmware/balance/src/wifi_secrets.h`에 집 Wi-Fi와 로컬 PC LAN IP를 넣고 `COM4`에 업로드.
   - 브라우저 `http://127.0.0.1:8780/robot`에서 실시간 50Hz 그래프·세션 전환·CSV 내보내기 확인.
3. **`SCRUM-360` 지터 4조건 실측 (`COM4` 로그 → `docs/journal/data/` 저장)**:
   - 조건 1: **Wi-Fi OFF (`BtnC` OFF)** — 기준선 (`5000 ± 2µs` 재확인)
   - 조건 2: **Wi-Fi 연결 시도 / 끊김 재연결** — 공유기 연결·백오프 중 Core 1 최대 지터 피크 측정
   - 조건 3: **정상 UDP 50Hz 스트리밍 (`BtnC` ON, 수신기 ON)** — 지터 `min/avg/max/over` + 서버 패킷 유실률 측정
   - 조건 4: **수신기 OFF / 목적지 응답 없음** — Core 1 지터 무영향 및 큐 드롭 동작 확인
4. **홈서버 반영 (별도 단계, 사용자 지시 시에만)**:
   - `agent-job-scheduler` PR 머지 후, 사용자 승인을 받아 홈서버에 `agent-robot-telemetry` systemd 서비스 등록 및 LAN UDP 5050 방화벽 확인, 펌웨어 목적지 IP를 홈서버 LAN IP로 변경.

---

## 8. 빌더에게 맡기는 사항 (Left to the Builder)

- `robot.html` Canvas 2D의 세부 색상 팔레트, 격자 눈금 간격, 툴팁 배치.
- `telemetry_queue` 내부 링 버퍼의 인덱스 연산 구현 세부사항.
- `robot_receiver.py`의 SQLite 정리(retention) 주기 세부 값.
- 후속 일감(HMAC-SHA256 인증 추가) Jira 등록은 본 설계 승인 후 별도 티켓으로 생성한다.
