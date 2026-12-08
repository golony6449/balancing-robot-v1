# 2026-12-08 — 다시 굽지 않고 PID 바꾸기: 양방향 무선 튜닝 통로 설계와 역할 분리 구현 (SCRUM-363)

## 이 노트에 대해

- **출처:** 2026-12-08 밤(21:23~23:30) Gemini(Antigravity CLI, `gemini-4-neon-high`) 세션. `SCRUM-394`(UDP 텔레메트리 HMAC-SHA256) 머지·홈서버 반영 직후, 다음 단계인 `SCRUM-363`(PID 계수를 실행 중에 바꾸는 통로 만들기)의 설계·구현 계획·역할 분리 병렬 실행(`1안`)·실기 및 홈서버 무선 E2E 검증까지 마친 기록이다.
- **앞 노트:** [`2026-12-07-telemetry-hmac-and-quota.md`](2026-12-07-telemetry-hmac-and-quota.md) (HMAC-SHA256 서명·검증, 쿼터 급등 분석, 실기·홈서버 반영)
- **관련 일감:** `SCRUM-363` (상위 `SCRUM-344`, 대상 레포 `balancing-robot-v1` + `agent-job-scheduler`)
- **따옴표와 근거 표기:** 앞 노트와 같다. 사용자 발언은 원문 그대로, AI의 답은 요약. `실측`, `문헌 기반`, `추정`, `확인 필요`.

---

## 0. 시작 — 다음 단계 확인과 숨어 있던 하드웨어 제약

- 사용자: "다음 단계는 뭐 하면 돼?"
- Jira 에픽 `SCRUM-339`(`plan-balancing-robot`)와 `SCRUM-344` 하위 태스크를 확인하니 모터 드라이버(`SCRUM-361`)·안전 게이트(`SCRUM-362`)·HMAC 서명(`SCRUM-394`)이 모두 완료되어 있었고, 바로 다음 차례는 **`SCRUM-363`(PID 계수를 실행 중에 바꾸는 통로 만들기)**였다(`실측`). 그다음 `SCRUM-364`(각도 PID 구현)와 `SCRUM-365`(손으로 잡고 튜닝)는 사용자가 직접 작성하고 튜닝하는 단계다.
- 사용자: "응 가즈아"
- 코드를 훑어보다가 설계 방향을 단번에 결정짓는 제약 하나를 짚었다(`실측`, `CLAUDE.md`·`mode.h`):
  - **`SCRUM-372`·`SCRUM-370` 규칙상 USB가 꽂혀 있으면 만충이어도 충전 모드(또는 유선 모드)로 모터가 무조건 정지한다.**
  - 일감 본문에는 "시리얼 또는 네트워크로 계수를 바꾼다"라고 적혀 있었지만, 실제로 바퀴를 돌리며 튜닝(`SCRUM-365`·`368`)하려면 USB 선을 빼야 하므로 **Wi-Fi(UDP + `SCRUM-394` HMAC 서명) 무선 통로가 필수**이고 시리얼은 USB 벤치 테스트용 보조 통로가 된다.

---

## 1. 이 단계에서 배워 갈 것 (웹 개발자 번역판)

1. **단일 라이터(Single Writer) 원칙 지키기 — `127.0.0.1:5051` 로컬 제어 HTTP.**
   홈서버의 `/robot` 대시보드(`dashboard/server.py`)는 `SCRUM-358/359`부터 SQLite를 읽기 전용(`mode=ro`)으로만 열어 쓰기 경합을 원천 차단해 왔다. 대시보드에 튜닝 폼을 붙인다고 SQLite에 직접 `INSERT`하게 만들면 이 원칙이 깨진다. 대신 이미 UDP 5050과 SQLite 쓰기 연결을 독점하는 `robot_receiver.py`가 `127.0.0.1:5051`에 내부 전용 제어 HTTP 스레드를 열고, 대시보드는 요청만 중계한다. 웹 아키텍처로 치면 **CQRS + 내부 RPC(Sidecar)** 구조로 읽기 서비스와 쓰기·소켓 소유 프로세스를 분리한 셈이다.
2. **이미 열린 UDP 소켓 하나로 양방향 통신하기.**
   로봇이 0.1초마다 홈서버 UDP `5050`으로 서명된 `#v1` 패킷을 보내므로, 수신기는 가장 최근 검증 패킷의 `(로봇 IP, 송신 포트)`를 이미 알고 있다. 같은 소켓으로 `#cmd1`을 회신하고 로봇 `netTask`가 매 10ms마다 논블로킹 `udp.parsePacket()`으로 받으면, 새 방화벽 포트를 열 필요도 없고 공유기가 로봇에 매번 다르게 주는 DHCP IP를 사람이 알아낼 필요도 없다.
3. **UDP 신뢰성과 `Idempotency-Key` — 단조 `cmd_seq` + 멱등 ACK 재전송.**
   UDP는 패킷이 유실될 수 있어 수신기가 200ms 간격으로 최대 3회 재전송한다. 만약 로봇이 `save` 명령을 실행했는데 `#ack1`만 유실돼 수신기가 같은 `cmd_seq`를 다시 보내면, 로봇은 `cmd_seq == lastSeq`이면서 `(op, payload)`가 같을 때 **부작용(NVS 중복 쓰기 등)을 다시 실행하지 않고 직전 결과의 `#ack1`만 재송신**한다. 웹 결제 API의 `Idempotency-Key`와 똑같은 원리다. 반대로 `cmd_seq < lastSeq`이거나 `boot_id`가 다르면 재전송 공격으로 보고 조용히 버린다.
4. **임베디드 특유의 함정 — 모터 동작 중 플래시(NVS) 쓰기 차단.**
   웹 서버에서는 설정을 디스크에 저장해도 옆 스레드가 멈추지 않지만, ESP32에서 `Preferences`(NVS) 커밋은 내부적으로 SPI 플래시에 쓰는 동안 양쪽 코어의 플래시 캐시를 수 ms 멈출 수 있다(`문헌 기반`). 밸런싱 중 200Hz 제어 루프(5ms 주기)가 플래시 쓰기 때문에 밀리면 로봇이 넘어질 수 있다. 그래서 **`set`은 RAM에만 반영**하고, **명시적 `save`는 모터가 정지해 있을 때만 허용**(`safetyAllow || motorL != 0 || motorR != 0`이면 `motors_running` 오류)하는 안전 규칙을 설계에 박았다.
5. **시계열 그래프에 설정 변경 얹기 — 이벤트 테이블 + Carry-Forward 병합.**
   50Hz 텔레메트리 샘플 매 줄에 `kp, ki, kd, target_deg`를 매번 실으면 패킷 크기와 DB 용량이 낭비된다. 대신 변경이 일어날 때만 `param_events` 테이블에 1행씩 남기고, `/robot` Canvas 그래프에는 세로 점선·라벨 마커로 겹쳐 그린다. CSV 내보내기 시점에만 `t_ms` 기준으로 carry-forward 병합해 각 샘플 행 끝에 적용 계수를 채워 주면, 저장 용량은 아끼면서도 엑셀·파이썬 분석용 CSV는 스스로 완결된다.

---

## 2. 설계 대화와 빌더 검토

- **조작 통로 선택:** `/robot` 웹 대시보드(안 A) vs 노트북 CLI `python tools.py tune ...`(안 B)를 물었다.
  - 사용자: "A/B 둘다"
  - 둘 다 홈서버의 같은 `/api/robot/params` HTTP API를 호출하게 통일하면, 어느 쪽에서 바꿔도 ACK 확인·DB 기록·그래프 마커가 하나로 묶이고 노트북이 로봇 IP나 HMAC 키를 따로 가질 필요가 없다. 홈서버 `dash.golony.dev`는 테일넷 전용 IP 제한으로 보호돼 앞단에 별도 HTTP 인증이 없으므로(`kb/homeserver.md` 확인), CLI도 파이썬 표준 라이브러리 `urllib.request`만으로 바로 붙는다.
- **파라미터 구성과 영속성:** `kp`, `ki`, `kd`, `target_deg` 4개 노출(향후 `SCRUM-367` 속도 루프 확장을 위한 `key=value` 구조)과, `set`은 RAM 적용 + 명시적 `save` 시 NVS 저장안을 제안했다.
  - 사용자: "1. 그렇게하자 / 2. 그렇게 하자"
- **아키텍처 접근 선택:** 3가지 안(1: 기존 UDP 5050 양방향 + `127.0.0.1:5051` 로컬 제어 HTTP + `param_events` 마커 / 2: SQLite 명령 큐 / 3: ESP32 HTTP 서버) 중 접근 1을 추천했다.
  - 사용자: "1"
- **설계서 작성 및 빌더 검토(`실측`):** 전체 설계서([`2026-12-08-pid-tuning-channel-design.md`](../superpowers/specs/2026-12-08-pid-tuning-channel-design.md)) 초안을 쓴 뒤, 구현자 관점의 별도 검토 서브에이전트에게 구멍을 찾게 했다. 그 결과 계획 전에 꼭 닫아야 할 3가지 틈이 잡혔다:
  1. `param_events` DDL에 `rev` 컬럼이 빠져 있어, CLI로 바꾼 뒤 브라우저가 SSE `event: params`를 받아도 `rev` 표시를 갱신하지 못할 뻔했다 → `rev INTEGER NOT NULL DEFAULT 0` 컬럼과 마이그레이션을 추가.
  2. `GET /api/robot/params`(초기 로드·오프라인 조회)와 `POST action="get"`(실시간 로봇 왕복 — CLI `tune get`·웹 새로고침 버튼)의 역할을 명확히 분리하고, USB 시리얼로 값을 바꾼 뒤 `get`을 눌렀을 때 최신 DB 값과 다르면 `action='sync'` 이벤트를 기록해 그래프와 어긋나지 않게 보강.
  3. `dash.golony.dev` 앞단 인증 유무는 `kb/homeserver.md` 확인 결과 테일넷 IP 제한 단독임을 설계서에 명시.
- 수정된 설계서를 전달하자 사용자가 승인했다.
  - 사용자: "진행하자"

---

## 3. 구현 계획과 역할 분리 전략 (1안)

- 두 레포에 대해 테스트·인터페이스·`Review Focus`를 고정한 구현 계획을 작성했다:
  - 펌웨어 + 노트북 CLI: [`2026-12-08-pid-tuning-channel-firmware-1.md`](../superpowers/plans/2026-12-08-pid-tuning-channel-firmware-1.md) (작업 1~3)
  - 서버 수신기 + 대시보드: [`2026-12-08-pid-tuning-channel-server-1.md`](../superpowers/plans/2026-12-08-pid-tuning-channel-server-1.md) (작업 1~4)
- `junior-selector` 기준으로 구현 주체를 나눴다:
  - **시니어 서브에이전트(네온, 병렬 2명):** 보안·인증(HMAC-SHA256 양방향 검증·재전송 방지)과 멀티코어/스레드 동시성·NVS 안전 게이트가 걸린 핵심 작업(펌웨어 작업 1·2, 서버 작업 1~3).
  - **주니어(`ds-loop`):** 인터페이스가 완전히 닫힌 비보안 CLI·웹 UI 작업(펌웨어 작업 3 `tools/tune.py`, 서버 작업 4 대시보드 프록시·`/robot` UI·마커).
- 사용자: "1안으로 하자. 그 전에 지금까지 한거 집필노트 써주고, 1안 진행할때도 집필노트 남겨줘"

---

## 4. 1안 실행 기록 — 시니어·주니어 역할 분리 병렬 구현과 Qwen 검토 (`실측`)

### 4.1 워크트리 준비와 보안·동시성 핵심(시니어 2명 병렬)
- 두 레포에 `feature/SCRUM-363` 워크트리를 만들고(`ds-worktree.py prepare`), 설계서·구현 계획·집필 노트 초안을 커밋했다(`a0e6847`, `a9eee83`). Jira `SCRUM-363`도 시작 댓글과 함께 `진행 중`으로 전환했다.
- 시니어 서브에이전트 2명(네온, `Model="inherit"`)을 병렬로 띄웠다. 이때 펌웨어 시니어 브리프 초안에 공용 시크릿 파일 이름을 "절대 읽지 말라"는 금지 문구로 적었다가 `secrets-guard` 훅에 한 번 걸려 문구를 일반 표현으로 고쳐 다시 호출했다(`실측`). 어제 `qwen-review` 스캐너와 마찬가지로, 금지 안내 문구도 도구 인자 검사에 그대로 잡힌다는 운영 교훈을 다시 확인했다.
- **펌웨어 시니어 (`balancing-robot-v1` 작업 1·2):**
  - 커밋 `ace29e7`: 순수 C++ `pid_params.{h,cpp}`, `pid_protocol.{h,cpp}`(`#cmd1`/`#ack1` HMAC-SHA256, 단조 `cmd_seq`·멱등 캐시, 시리얼 파서) 및 Unity PC 단위 테스트(`test_pid_tuning` 9개).
  - 커밋 `741d4f4`: `pid_store.{h,cpp}`(NVS `"balpid"`), `shared_state` 스핀락, `pid_service`(FreeRTOS 뮤텍스 직렬화 + 모터 동작 중 `save` 시 `motors_running` 거부), `net_task` 논블로킹 `udp.parsePacket()` 양방향 처리, `main.cpp` `setup()` 로드·`controlTask` 읽기·`uiTask` 128B 고정 버퍼 시리얼 명령.
  - 검증(`실측`): `pio test -e native` **36/36 통과**(기존 안전 게이트 19 + HMAC 8 + 신규 PID 튜닝 9), ESP32 `bala2fire` 빌드 성공(`RAM 1.4%`, `Flash 34.2%`, 시크릿 헤더 없는 상태에서도 통과).
- **서버 시니어 (`agent-job-scheduler` 작업 1~3):**
  - 커밋 `28567c2`: `robot_telemetry/protocol.py` 양방향 `#cmd1`/`#ack1` HMAC 서명·fail-closed 검증·파라미터 범위 검증.
  - 커밋 `938b5d7`: `robot_telemetry/storage.py` `sessions.last_cmd_seq` 무중단 마이그레이션 및 `param_events`(`rev` 포함) 테이블·읽기/쓰기 API.
  - 커밋 `09da250`: `robot_telemetry/control_http.py`(`127.0.0.1` 고정 바인딩), `receiver.py` 3회×200ms 재전송·자동 `init`/`sync`·`robot_receiver.py --control-port 5051`.
  - 검증(`실측`): 대상 3개 스위트 **72 passed**, 전체 회귀 **2,423 passed**.
  - 시니어가 완료 보고에 `param_events`의 실제 JSON 스키마(`tMs`와 `params` 중첩 객체)를 명시해 주어, 이어지는 작업 4 주니어 프롬프트에 그대로 넘겨 스키마 불일치를 원천 차단했다.

### 4.2 비보안 CLI·대시보드 UI(주니어 `ds-loop` 병렬)와 Qwen 검토
- 시니어가 끝난 워크트리부터 바로 주니어(`ds-loop.py --high-risk --brief`)를 이어 붙였다. 두 작업 모두 자동 선택 규칙에 따라 **Gemini Flash** 구독 백엔드가 선택되어 주니어 API 비용은 `$0.00`(DeepSeek 잔액 `$7.52 → $7.52` 무변동)이었다(`실측`).
- **펌웨어 CLI (`balancing-robot-v1` 작업 3, [PR #20](https://github.com/golony6449/balancing-robot-v1/pull/20)):**
  - `tools/tune.py`·`tools.py`·`tests/test_tune.py`·`tests/test_tools.py` 구현(`322ffb7`, 표준 라이브러리 `unittest` 통과).
  - Qwen 검토(`20261208-224002-scrum-363`, `$0.0483`): `qwen3.8-flash` 0건, `qwen3.7-plus` 1건(`R1/major`, `scope`). 내용을 보니 주니어 프롬프트의 "작업 1·2는 이미 시니어가 커밋했으니 작업 3만 수정하라"는 문장과 PR 전체 diff(`main` 대비 시니어 커밋 포함)를 나란히 보고 "범위 위반"으로 오탐한 것이었다(`실측`). `git log --stat`으로 주니어 커밋(`322ffb7`)이 작업 3 파일 4개만 건드린 것을 확인하고 `qwen-review.py label --verdict invalid`로 닫았다. 실제 코드·보안 결함은 **0건**.
- **서버 대시보드 (`agent-job-scheduler` 작업 4, [PR #114](https://github.com/golony6449/agent-job-scheduler/pull/114)):**
  - `dashboard/robot_api.py`(읽기 전용 DB 유지, 프록시, SSE `event: params`, CSV carry-forward 병합)·`dashboard/server.py`(_check_json_post CSRF 적용)·`dashboard/static/robot.html`(PID 튜닝 패널·Canvas 세로 점선 마커·변경 이력) 구현(`af1b747`, 대상 5개 스위트 통과).
  - Qwen 검토(`20261208-224545-scrum-363`, `$0.0802`, `--large`): `qwen3.8-flash` **0건**, `qwen3.7-plus` **0건**으로 **1회 통과(`pass`)**.
- **역할 분리(1안) 회고:** 같은 PR 브랜치 위에서 시니어(보안·동시성) → 주니어(CLI·UI)로 핸드오프할 때, 시니어 완료 보고에서 실제 반환 스키마를 받아 주니어 TOML `notes`에 박아 주니 대시보드 1,400여 줄 변경이 Qwen 1회 통과로 깔끔히 끝났다. 반면 주니어 프롬프트에 "앞선 작업은 시니어가 했다"는 제약을 적으면 PR 전체 diff를 보는 리뷰어가 범위 위반으로 오탐할 수 있다는 점도 새로 발견했다.

---

## 5. COM4 실기 벤치 검증 (`실측`)

- `wifi_secrets.h`(git 제외 파일)만 워크트리로 복사해 굽기 담당 최경량 서브에이전트(`flash_lite`)로 `COM4`에 펌웨어를 올렸다(`SUCCESS`).
- DTR/RTS를 내린 채 열고 RTS 0.1초 리셋 펄스로 부팅한 뒤 시리얼 벤치 명령을 차례대로 검증했다(`실측`):
  1. **첫 부팅(NVS 미저장 상태):** `pid: kp=0.0000 ki=0.0000 kd=0.0000 target_deg=0.0000 source=default`, `net: enabled=1 state=connected rssi=-37 tx_pkt=4 drop=78 q=0 rx_cmd=0 rx_inv=0`
  2. **시리얼 `get` / `set` / 범위 초과 / `save`:**
     - `pid get` → `pid: ok rev=0 kp=0.0000 ki=0.0000 kd=0.0000 target_deg=0.0000 persisted=0`
     - `pid set kp=12.5 kd=0.45 target_deg=-0.3` → `pid: ok rev=1 kp=12.5000 ki=0.0000 kd=0.4500 target_deg=-0.3000 persisted=0` (직후 `jitter: min_us=4997 avg_us=5000 max_us=5003 over=0` — RAM 변경이 200Hz 제어 주기에 준 영향 0)
     - `pid set kp=999` → `pid: err reason=out_of_range` (기존 값 불변)
     - `pid save` → `pid: ok rev=1 kp=12.5000 ki=0.0000 kd=0.4500 target_deg=-0.3000 persisted=1`
  3. **재부팅 후 NVS 복원:** 리셋 직후 `pid: kp=12.5000 ki=0.0000 kd=0.4500 target_deg=-0.3000 source=nvs` 출력 확인.
  4. **안전 기본값 복원:** `pid reset` → `persisted=0`, 이어 `pid save` → `kp=0.0000 ... persisted=1`, 이후 정상 주행 기준 지터 `min_us=4997 avg_us=5000 max_us=5003 over=0` 유지.
- **눈여겨볼 실측 1건:** 평상시와 RAM `pid set` 직후에는 1초 지터가 `4997~5003µs`로 안정적이었지만, `pid save`(NVS 플래시 쓰기) 직후 구간에서는 1차 `4985~5015µs`, 2차 직후 구간에서 `min_us=4000 max_us=6000 over=1`(1ms 지연 뒤 다음 틱에 만회)이 관측됐다(`실측`, NVS 플래시 쓰기 또는 Wi-Fi 인터럽트 겹침으로 `추정`). 설계 단계에서 **모터가 도는 중에는 `save`를 차단(`motors_running`)**하도록 안전 규칙을 걸어 둔 선택이 실기에서도 타당했음을 확인했다.

---

## 6. 머지, 홈서버 반영, 그리고 첫 무선 E2E 왕복 (`실측`)

- 사용자: "1, 2 고고 / 집필노트 필수야!"
- 두 PR을 머지하고 워크트리·진행 탭을 정리한 뒤(`ds-worktree.py finish --merge`), Jira `SCRUM-363`을 `완료`로 마감했다:
  - `balancing-robot-v1` PR #20 → `main` (`c9a75b5`)
  - `agent-job-scheduler` PR #114 → `main` (`4aed99b`)
- **홈서버 반영 (`실측`, `homeserver` 세션):**
  - 어제(`SCRUM-394`) 배운 교훈대로 머지만 믿지 않고 홈서버 세션에 `git pull --ff-only`(`8cd985d → 4aed99b`)와 `agent-robot-telemetry`·`agent-dashboard` 재시작, `ActiveEnterTimestamp`(`2026-12-08 23:05:57 KST`)까지 직접 확인했다.
  - 놀라운 장면 하나: 수신기가 새 코드로 올라오자마자 별도 조작을 하기도 전에 살아 있던 로봇(`bala2-v1`, 세션 11)의 `#v1` 패킷을 포착해 자동으로 `#cmd1,...,get,-`을 보냈고, 로봇이 HMAC 검증 후 `#ack1`을 돌려줘 **`action=init, source=sync, rev=1, persisted=true`** 행이 `param_events`에 자동 기록됐다(`실측`). `http://127.0.0.1:5051/params`와 `http://127.0.0.1:8780/api/robot/params` 모두 즉시 `HTTP 200`, `online: true`를 응답했다.
- **노트북 CLI ↔ 홈서버 ↔ 로봇 실기 무선 E2E (`실측`, `https://dash.golony.dev`):**
  1. `python tools.py tune get` → `OK rev=1 kp=0.0000 ki=0.0000 kd=0.0000 target_deg=0.0000 [NVS]` (같은 값이라 중복 `param_events` 행을 쌓지 않음, `cmdSeq=2` 소비 확인)
  2. `python tools.py tune set --kp 10.5 --kd 0.35 --target-deg -0.25` → `OK rev=2 kp=10.5000 ki=0.0000 kd=0.3500 target_deg=-0.2500 [RAM]` (`cmdSeq=3`, `id=2`)
  3. `python tools.py tune set --kp 999` → `오류 (HTTP 400 out_of_range): 파라미터가 허용 범위를 벗어났습니다.` (종료 코드 `1`, 서버 선검증 단계에서 차단돼 로봇에 보내지 않음)
  4. `python tools.py tune save` → `OK rev=2 kp=10.5000 ki=0.0000 kd=0.3500 target_deg=-0.2500 [NVS]` (`cmdSeq=4`, `id=3`)
  5. `python tools.py tune reset` → `OK rev=3 kp=0.0000 ki=0.0000 kd=0.0000 target_deg=0.0000 [RAM]` (`cmdSeq=5`, `id=4`)
  6. `python tools.py tune save` → `OK rev=3 kp=0.0000 ki=0.0000 kd=0.0000 target_deg=0.0000 [NVS]` (`cmdSeq=6`, `id=5`, 안전 기본값 복원)
- **세션 DB·CSV 그래프 기록 확인 (`실측`):**
  - `GET /api/robot/sessions/11/params`에 총 5건(`init`, `set`, `save`, `reset`, `save`)이 `tMs`·`rev`·`persisted`와 함께 정확히 기록됐다.
  - `GET /api/robot/sessions/11/export.csv` 헤더 끝에 `kp,ki,kd,target_deg` 4개 컬럼이 추가됐고, `kp=10.5`로 설정돼 있던 구간(`tMs=1097582~1287153`)의 샘플 **9,483개 행**에 `10.5`가 carry-forward로 채워진 뒤 `reset` 이후 `0.0`으로 돌아간 것을 확인했다. 마지막 샘플의 `jitter_max_us`는 `5004µs`로 안정적이었다.
- **다음 단계:** 이제 `SCRUM-363`의 모든 통로가 열렸다. 다음은 사용자가 직접 **`SCRUM-364`(각도 PID 구현)**에서 `controlTask`의 `const PidParams pid = sharedReadPidParams();`를 꺼내 각도 오차로 모터 출력을 계산하고, USB를 뺀 배터리 상태에서 `https://dash.golony.dev/robot` 그래프와 `python tools.py tune`으로 **`SCRUM-365`(손으로 잡고 각도 PID 튜닝)**를 진행하면 된다.

---

## 7. 도구 운영 메모 — 허용 팝업이 갑자기 많았던 이유 (`실측`)

- E2E 검증까지 마친 뒤 사용자가 세션 운영에서 느낀 불편을 바로 짚었다.
  - 사용자: "왜 갑자기 허용해달라는게 많지?"
- 오늘 세션의 명령 이력을 되짚어 보니 원인이 세 갈래로 겹쳐 있었다(`실측`):
  1. **외부 워크트리 2개 + 서브에이전트 3개 병렬 실행:** 현재 워크스페이스(`D:\Programming\balancing-robot-v1`) 바깥에 있는 Orca 워크트리 두 곳과 `agent-job-scheduler` 레포를 동시에 다루며, 시니어·굽기 서브에이전트까지 각자 샌드박스 밖(`BypassSandbox: true`) 명령을 띄웠다.
  2. **내장 파일 도구 대신 셸 명령 사용:** `read_file`/`write_file`로 처리할 수 있는 파일 복사·삭제·간단한 확인에 `Copy-Item`, `New-Item`, `Remove-Item`, `python -c`를 써서 매번 승인 프롬프트가 떴다.
  3. **자주 쓰는 테스트·CLI 접두사 누락:** 전역 자동 허용 목록(`AGY_DEFAULT_ALLOW`)에 `python tools.py *`, `python -m unittest *`, `pytest *`가 빠져 있었다.
- 누락된 세 가지 접두사를 공용 설정 레포(`golony-claude-support`, 커밋 `f2ae356`)에 추가하고 `scripts/install.py`로 즉시 반영했다.
  - 사용자: "응 좋아."
- 에이전트 운영 습관도 함께 다잡았다: 파일 읽기·쓰기는 반드시 내장 도구를 우선 쓰고, 외부 경로 작업이나 `BypassSandbox: true` 호출을 최소화한다.

---

## 8. 마무리 — 뼈대 완료, 다음부터는 진짜 세우기

- 사용자: "다음은 뭐 남았지?"
- 사용자: "아니 여기까지만 하고 집필노트 마무리해줘. 자러갈래."
- 오늘 `SCRUM-363`을 끝으로 `SCRUM-339`(`balancing-robot-v1`)에서 AI가 맡았던 **뼈대 작업이 모두 완료됐다**:
  - 센서·상보 필터 뼈대, FreeRTOS 2코어 분리, USB 충전/유선 모터 차단(`SCRUM-372`/`370`), 텔레메트리 UDP 스트리밍 + `/robot` SSE 대시보드, HMAC-SHA256 양방향 인증(`SCRUM-394`), 모터·엔코더 드라이버(`SCRUM-361`), 안전 게이트(`SCRUM-362`), 그리고 오늘 완성한 **무선 PID 튜닝 통로(`SCRUM-363`)**까지.
- 남은 일감은 총 2개 작업(서브태스크 6개)으로, 이제부터는 로봇이 실제로 균형을 잡게 만드는 **핵심 제어** 구간이다:
  1. **`SCRUM-344` 모터 제어와 각도 PID 만들기 (잔여 2개):**
     - `SCRUM-364` 각도 PID 구현하기 *(담당: 사용자)*
     - `SCRUM-365` 손으로 잡고 각도 PID 튜닝하기 *(담당: 사용자)*
  2. **`SCRUM-345` 속도·위치 루프를 더해 혼자 서기 (잔여 4개):**
     - `SCRUM-366` 엔코더로 바퀴 속도 계산하기 *(담당: 사용자)*
     - `SCRUM-367` 속도 루프로 목표 각도 조정하기 *(담당: 사용자)*
     - `SCRUM-368` 튜닝으로 혼자 서 있기 *(담당: 사용자)*
     - `SCRUM-369` 공장 펌웨어(`m5stack/M5Bala2`)의 계수·주기와 비교하기 *(담당: 함께)*
- **오늘의 숫자로 남기는 한 줄 요약 (`실측`):** 두 레포 PR 머지(`#20`·`#114`), 단위·회귀 테스트 전량 통과(펌웨어 36/36, 서버 2,423 passed), 주니어 API 비용 `$0.00`(Gemini Flash 구독 자동 선택), Qwen 코드 리뷰 총 `$0.1285`(`$0.0483` + `$0.0802`), 홈서버 실서비스 반영 및 무선 튜닝 왕복·CSV carry-forward 9,483행까지 한 번에 확인 완료. 로봇은 안전 기본값(`0, 0, 0, 0 [NVS]`) 상태로 다음 세션의 첫 각도 PID 출력을 기다리고 있다.
