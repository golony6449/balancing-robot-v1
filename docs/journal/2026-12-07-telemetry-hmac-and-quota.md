# 2026-12-07 (아침) — 서명 있는 패킷과 한밤중의 쿼터 고갈: HMAC-SHA256 구현 및 핸드오프 (SCRUM-394)

## 이 노트에 대해

- **출처:** 2026-12-06 밤(22:22~22:51) ~ 2026-12-07 아침(07:42~07:55) Gemini(Antigravity CLI, `gemini-4-carbon-high`) 세션. `SCRUM-362` PR #18 머지 직후 Claude 세션에서 이어받아 `SCRUM-394`(UDP 텔레메트리 패킷 HMAC-SHA256 서명·검증)의 설계·구현·단위 테스트·빌드까지 마치고 다시 Claude 세션으로 넘긴 기록이다.
- **앞 노트:** [`2026-12-06-motor-safety-gate.md`](2026-12-06-motor-safety-gate.md) (안전 게이트, 래치, 비상 정지, Claude → Gemini 핸드오프)
- **관련 일감:** `SCRUM-394` (`balancing-robot-v1` 펌웨어 + `agent-job-scheduler` 수신기)
- **따옴표와 근거 표기:** 앞 노트와 같다. 사용자 발언은 원문 그대로(오타 포함), AI의 답은 요약. `실측`, `문헌 기반`, `추정`, `확인 필요`.

---

## 0. 시작 — PR #18 머지와 일감 순서 바꾸기

- Claude 세션에서 넘어온 첫 번째 행동은 안전 핵심 경로로 분류된 `SCRUM-362`(모터 안전 게이트, PR #18)의 명시적 머지 승인을 받는 것이었다. 워크트리 상태·커밋(`4fedee7`, `2729912`)·단위 테스트 19개 통과(`실측`)를 검증한 뒤 물었다.
- 사용자: "머지하자"
- PR #18을 `main`에 머지(`3001cb2`)하고 `SCRUM-362`를 완료로 닫았다. 이때 한 가지 운영 함정을 피했다(`실측`): 핸드오프된 Gemini 세션 자신이 `scrum-362` 워크트리의 터미널 위에서 돌고 있어서, 평소대로 `ds-worktree.py finish`가 `orca worktree rm --force`를 실행하면 현재 대화 세션 자체가 강제 종료된다(`orca worktree rm --help` 확인). 그래서 `--keep-worktree`로 머지만 끝내고 진행 탭(`ds-watch`)만 따로 닫았다.
- 다음 순서로 원래 계획(`SCRUM-363`, 실행 중 PID 계수 변경 통로)과 `SCRUM-394`(UDP 패킷 HMAC-SHA256 서명·검증) 중 무엇을 먼저 할지 물었다. `SCRUM-363`부터 처음으로 **서버 → 로봇 방향 명령**이 열리고 그 명령이 모터 제어 계수를 바꾸므로 인증이 먼저 있어야 안전하다.
- 사용자: "1." (권장안인 `SCRUM-394` 먼저 진행 선택)

---

## 1. 이 단계에서 배워 갈 것 (웹 개발자 번역판)

1. **TLS 없는 길에서 "발신자 증명 + 무결성"만 떼어 오기 (= 웹훅 `X-Hub-Signature-256`).**
   웹에서는 HTTPS가 암호화·인증·무결성을 한 번에 주지만, ESP32의 5ms 제어 루프 옆에서 초당 10번 쏘는 UDP에 TLS/DTLS 세션을 얹으면 메모리와 블로킹 부담이 크다. 집 안 LAN에서 로봇 기울기 숫자 자체는 기밀이 아니지만 **"진짜 내 로봇·내 서버가 보낸 변조 안 된 패킷인가"**는 중요하다. 대칭키 HMAC-SHA256 하나면 패킷당 수십 마이크로초로 검증이 끝난다(`문헌 기반`).
2. **"무엇에 서명할 것인가" — 정준화(Canonicalization) 함정.**
   JWT나 AWS SigV4에서 겪듯 양쪽이 서명하는 바이트열이 1바이트라도 다르면(`\r\n` vs `\n`, 끝 개행 유무, 파싱한 float를 다시 찍을 때 `1.20` vs `1.2`) 검증이 깨진다. 파싱된 숫자를 재조립하지 않고 **전송된 원시 텍스트 그대로** 서명해야 하며, 샘플 본문만 서명하면 공격자가 헤더(`device_id`, `boot_id`, `pkt_seq`)만 바꿔치기할 수 있으므로 JWT가 `header.payload`를 함께 서명하듯 헤더 메타데이터까지 서명 범위에 묶어야 한다.
3. **상수 시간 비교(Constant-time comparison).**
   일반 문자열 비교(`==`, `memcmp`)는 첫 틀린 바이트에서 바로 종료되어 응답 시간 차이로 서명을 추측할 여지를 준다(`문헌 기반`). 서버는 Python 표준 `hmac.compare_digest`를, 펌웨어는 `volatile` 누적 XOR(`constantTimeEqual`)을 쓴다.
4. **스키마 미리 열어 두기와 무중단 배포.**
   `SCRUM-343`에서 헤더 5번째 칸 `<auth>`를 미리 예약해 두었고, 기존 수신기(`protocol.py`)가 128자 이내의 비공백 문자열을 통과시키게 짜여 있었다(`실측`). `hmac256:<64자리 hex>`(72자)를 실어도 전체 패킷은 약 381B(상한 1024B 이내)라 펌웨어를 먼저 구워도 기존 수신기가 죽지 않는다. 반대로 새 수신기는 **fail-closed**로 올려 키 미설정·미서명(`-`)·불일치 패킷을 모두 `invalid_packets`로 드롭한다.
5. **암호·프로토콜 코드도 하드웨어 밖에서 먼저 맞대어 보기.**
   펌웨어 HMAC-SHA256과 패킷 포매터를 Arduino 의존 없는 순수 C++로 두면 기기에 굽기 전에 PC(`pio test -e native`)에서 RFC 4231 표준 벡터와 Python `hmac`의 출력을 바이트 단위로 대조할 수 있다.

---

## 2. 설계와 구현 (여기까지 한 것)

- 짧은 설계안을 내고 확인을 구하자 사용자가 답했다:
  - 사용자: "잊지말고 집필노트 써주고."
  - 사용자: "1. 응 좋아. / 2. 머지하고 한번에 하자."
- 확정한 프로토콜 서명 규격:
  - 정준 입력: `#v1,<device_id>,<boot_id>,<pkt_seq>\n<sample_1>\n...<sample_n>` (맨 끝 `\n` 제외)
  - `<auth>` 값: `hmac256:<64자리 소문자 hex>` (펌웨어에 키가 비어 있으면 `-` 폴백 유지, 수신기는 fail-closed)
- 두 레포 워크트리(`feature/SCRUM-394`)를 만들고 시니어 서브에이전트 둘(펌웨어·수신기)을 병렬로 띄워 구현했다.
  - **펌웨어(`balancing-robot-v1`):** 순수 C++ `hmac_sha256.{h,cpp}`(FIPS 180-4 SHA-256 + RFC 2104 HMAC-SHA256, 스트리밍 컨텍스트와 `secureZero` 민감 버퍼 소거 포함)와 `telemetry_packet.{h,cpp}` 서명 조립. 스트리밍 해시 업데이트를 써서 `netTask`(스택 6144B)에 정준 메시지용 큰 중복 버퍼를 잡지 않았다.
  - **수신기(`agent-job-scheduler`):** `robot_telemetry/protocol.py`의 `parse_verified_packet`(`hmac.compare_digest`), `robot_telemetry/auth.py`의 공용 시크릿 클라이언트 로더 + `CachedSecret`(초기 실패 시 매 패킷 서브프로세스를 띄우지 않고 60초 간격 재시도, `repr` 은닉), `RobotTelemetryReceiver`의 fail-closed 전환.
- **검증(`실측`):**
  - 펌웨어 PC 단위 테스트(`pio test -d firmware/balance -e native`): 총 **27개 통과** (`test_motor_safety` 19개 + `test_telemetry_hmac` 8개: RFC 4231 짧은 키·131B 긴 키, 청크 경계 스트리밍, 상수 시간 비교, 무서명 폴백, Python 교차 골든 벡터 2종, 버퍼 부족 안전 실패).
  - 펌웨어 타깃 빌드(`python tools.py build balance`): `bala2fire` 성공(`RAM 1.4%`, `Flash 34.0%`, `wifi_secrets.h` 없는 상태에서도 빌드 통과).
  - 수신기 단위·통합 테스트(`pytest`): 로봇 프로토콜·수신기·저장소·대시보드 테스트 **66개 통과** 및 전체 회귀 스위트 통과.
- **도구 함정 하나(`실측`):** Qwen 검토 스크립트(`qwen-review.py`)의 자체 시크릿 스캐너(`scan_secrets`)를 미리 돌려 보니, 테스트 파일의 `TEST_SECRET = "test-shared-secret-394"` 상수가 걸렸다(`assigned_secret`). 변수명에 `secret`이 들어가고 우변이 영문+숫자 16자 이상이면 실제 키가 아니어도 차단하는 규칙 때문이었다. 골든 벡터 문자열은 그대로 두고 상수 이름만 `DUMMY_HMAC_KEY`로 바꾸어 오탐을 없앴다.

---

## 3. 한밤중의 429 — 제미나이 사용량이 급등한 진짜 이유 (`실측`)

- 밤 22:49, 두 시니어 서브에이전트가 코드 작성을 막 끝낸 직후 동시에 멈췄다: `RESOURCE_EXHAUSTED (code 429): Individual quota reached. Resets in 2h31m14s`(`실측`).
- 사용자: "갑자기 제미나이 사용량이 엄청 올랐어. 원인이 뭐야."
- 다음 날 아침 한도가 풀린 뒤:
  - 사용자: "이어서 ㅐ봐"
  - 사용자: "여기까지만 하고 집필노트 작성하고 클로드로 핸드오버하자. / > 어제부터 갑자기 제미나이 사용량이 엄청 올랐어. 원인이 뭐야."
- 로그와 설정(`transcript.jsonl`, `services.json`, `golony-claude-support` 커밋, 홈서버 Orca 터미널 목록)을 대조해 찾은 원인은 **세 가지가 같은 날 한 계정의 쿼터 버킷에 겹친 것**이었다(`실측`):
  1. **이 세션의 최상위 모델 × 3 병렬 실행(직접 방아쇠):** 세션 시작 때 모델이 가장 무거운 추론 모델인 `gemini-4-carbon-high`로 설정되어 있었는데, PL이 시니어 서브에이전트 2개를 `Model="inherit"`로 동시에 띄웠다. 로그를 보면 불과 **7분(22:43~22:51)** 동안 `carbon-high` 3개 세션이 긴 사고(thinking) 토큰을 쏟아내며 **출력 토큰만 합계 약 45,300개 이상**(펌웨어 시니어 한 스텝에서만 출력 `17,140` 토큰, 수신기 시니어 한 스텝에서 `9,515` 토큰), 캐시 포함 누적 입력 약 50만 토큰을 소모했다.
  2. **어제(12월 6일) 바뀐 주니어 기본 백엔드(`plan-junior-backends`, `SCRUM-426`·`427`):** 그전까지 `ds-loop` 주니어는 DeepSeek 종량제만 써서 Gemini 한도를 전혀 쓰지 않았다. 12월 6일부터 PL이 agy일 때와 긴 작업(`--large`)일 때 **주니어 1순위가 Gemini(`ds-run.py --backend gemini`)** 로 바뀌어 주니어 구현 루프까지 같은 구독 한도를 쓰기 시작했다.
  3. **홈서버 상시·스케줄러 세션의 동시 사용:** `agent-job-scheduler/services.json`의 PL 기본 우선순위가 `preference: "agy"`로 되어 있어, 같은 날 밤 홈서버(`homeserver`)에서도 `map-tagging`과 `agent-job-scheduler`(`SCRUM-431`)의 Antigravity 세션이 함께 돌며 같은 개인 쿼터를 나누어 쓰고 있었다.
- 웹 개발로 치면 **레이트 리밋 버킷 하나를 여러 서비스가 공유하는 상태에서, 배치 워커를 새로 그 버킷에 연결한 날 가장 비싼 인스턴스 타입으로 병렬 팬아웃(fan-out)까지 건 셈**이다. 시니어 서브에이전트라도 부모가 최상위 모델일 때는 `Model="inherit"`를 그대로 쓰지 않고 역할에 맞는 등급을 명시해야 한다는 교훈을 남겼다.

---

## 4. 다시 Claude에게 넘기다 (남은 일)

- 다행히 두 시니어가 429로 멈추기 직전에 구현 파일과 단위 테스트를 모두 디스크에 써 두어, 아침에 추가 모델 위임 없이 바로 테스트와 빌드를 돌려 통과를 확인하고 양쪽 Draft PR까지 올려 두었다.
- 이어받는 Claude 세션이 마무리할 일:
  1. 양쪽 Draft PR에 대해 `qwen-review.py` 검토 실행 및 정식 PR 전환(`gh pr ready`)
  2. 사용자 안내 후 공유 비밀키(`robot_telemetry_hmac` / `TELEMETRY_HMAC_KEY`) 등록 및 로봇 실기 굽기·수신 확인
  3. 사용자 승인 후 양쪽 PR 머지, 홈서버 반영, `SCRUM-394` 완료 마감 (이후 `SCRUM-363` 진행)
