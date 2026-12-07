# SCRUM-394 설계: UDP 텔레메트리 패킷 HMAC-SHA256 서명·검증

- **작성일**: 2026-12-06
- **관련 일감**: `SCRUM-394` (선행 설계: `docs/superpowers/specs/2026-11-30-wifi-streaming-design.md`, 후속 연계: `SCRUM-363`)
- **대상 레포**:
  - 펌웨어: `balancing-robot-v1`
  - 수신기: `agent-job-scheduler`

---

## 1. 의도와 배경 (Intent & Why)

`SCRUM-343`에서 구현한 UDP v1 텔레메트리는 패킷 헤더 5번째 필드에 `<auth>` 자리(`-`)만 예약해 두었다. 집 안 LAN이라도 인증이 없으면 잘못된 스크립트나 스푸핑 패킷이 세션 데이터를 오염시킬 수 있고, 특히 바로 다음 단계인 `SCRUM-363`(실행 중 원격 PID 계수 변경)부터는 서버→로봇 방향 명령이 모터 제어 계수를 직접 바꾸므로 공유 비밀키 기반 메시지 인증 구조가 선행되어야 한다.

이번 단계는 TLS/DTLS 세션 오버헤드 없이, Core 1(200Hz) 제어 주기에 영향을 주지 않으면서 패킷 무결성과 발신자 인증을 보장하는 대칭키 HMAC-SHA256 계약을 양쪽 레포에 확립한다.

---

## 2. 목표 / 비목표 / 절대 피할 것

### 목표 (Goals)
- 프로토콜 v1 헤더 `<auth>` 필드에 `hmac256:<64자리 소문자 hex>` 서명을 채우고, 수신기에서 상수 시간 비교(`hmac.compare_digest`)로 검증한다.
- 수신기(`agent-job-scheduler`)는 **fail-closed**로 동작한다: 공유 비밀키 미설정, `<auth>` 누락(`-`), 형식 오류, 서명 불일치 패킷은 모두 예외 없이 드롭하고 `invalid_packets` 카운터만 증가시킨다.
- 펌웨어(`balancing-robot-v1`)의 SHA-256/HMAC-SHA256 및 패킷 조립은 하드웨어 의존 없는 순수 C++로 작성해 `pio test -e native` 단위 테스트에서 RFC 4231 표준 벡터 및 Python 수신기 골든 벡터와 바이트 단위로 일치함을 증명한다.

### 비목표 (Non-Goals)
- 페이로드 암호화(기밀성): LAN 내 센서 수치 자체는 비밀이 아니며 무결성·인증만 다룬다.
- 서버→로봇 명령 패킷(`SCRUM-363`) 구현 자체: 단, 정준 서명 규칙과 공유 키(`robot_telemetry_hmac` / `TELEMETRY_HMAC_KEY`)는 그대로 재사용할 수 있게 설계한다.
- 대시보드 UI(`robot.html`) 변경: 기존 `invalidPackets` 지표로 드롭 여부를 그대로 확인한다.

### 절대 피할 것 (Anti-Goals)
- 비밀키(`wifi_secrets.h` 및 홈의 공용 시크릿 값)가 코드, 테스트, 로그, 예외 메시지, PR 본문, 커밋에 노출되는 것.
- Core 1 제어 루프(200Hz)에서 해시 연산이나 동적 할당을 수행하는 것(서명 조립은 기존과 동일하게 Core 0 `netTask`에서만 고정 버퍼로 수행).
- `CLAUDE.md`의 모터 안전 게이트(`motor_safety`), USB 연결 시 모터 차단, B 버튼 유선 모드, 기존 시리얼 상태 줄 형식을 변경하는 것.

---

## 3. 검토한 접근 방식 (Approaches)

| 결정 영역 | 검토한 선택지 | 채택 | 이유 및 트레이드오프 |
|---|---|---|---|
| **펌웨어 HMAC 구현** | A) 순수 C++ `hmac_sha256.{h,cpp}` 직접 포함<br>B) ESP-IDF `mbedtls/md.h` 호출 | **A) 순수 C++** | `[env:native]`에 `mbedtls`가 없어 B는 PC 단위 테스트에서 우회가 필요하다. A는 ~150줄 순수 C++로 RFC 4231 벡터와 패킷 포매터를 PC에서 바로 검증하며, Core 0에서 100ms마다 ~310B 해싱은 수십 µs에 불과하다. |
| **서명 대상 범위** | 1) 헤더 식별자(`#v1,device,boot,seq`) + 샘플 원문<br>2) 샘플 줄 원문만 | **1) 헤더 + 샘플 원문** | 샘플만 서명하면 다른 세션의 `device_id`/`boot_id`/`pkt_seq`로 헤더를 바꿔치기할 수 있다. 원시 텍스트를 그대로 서명해 float 재직렬화 오차를 원천 차단한다. |
| **수신기 미서명/키 부재 정책** | 1) Fail-closed (모두 `invalid_packets` 드롭)<br>2) 키 없으면 `-` 허용 | **1) Fail-closed** | 일감 완료 기준("올바른 서명 패킷만 저장, 불일치·누락은 드롭") 및 `webhook` 서비스 보안 원칙과 일치한다. `CachedSecret`으로 60초마다 키 로드를 재시도해 무중단 복구를 지원한다. |

---

## 4. 프로토콜 서명 규격 (v1 `<auth>` 확정)

### 4.1 정준 서명 입력 (Canonical Message)
줄바꿈 `\r\n`을 `\n`으로 정규화하고 패킷 맨 끝 `\n`을 제거한 상태에서, 첫 줄 헤더의 앞 4필드와 샘플 1~5줄을 `\n`으로 이은 UTF-8 바이트열(맨 끝 `\n` 없음):

```text
#v1,<device_id>,<boot_id>,<pkt_seq>
<sample_line_1>
...
<sample_line_n>
```

### 4.2 `<auth>` 형식
- 서명 시: `hmac256:<64자리 소문자 16진수>` (길이 72바이트).
- 펌웨어 폴백: `TELEMETRY_HMAC_KEY`가 정의되지 않았거나 빈 문자열(`""`)이면 `-`를 출력해 시크릿 파일이 없는 CI·개발 빌드 호환성을 유지한다.
- 수신기 검증: `<auth>`가 정확히 `hmac256:` 접두사 + `^[0-9a-f]{64}$`이고 `hmac.compare_digest(auth, expected_auth)`가 참일 때만 통과한다.

### 4.3 교차 검증용 골든 벡터 (테스트 전용 더미 키)
- 테스트 전용 키(실제 비밀키 아님): `"test-shared-secret-394"`
- 표본 1 (2샘플 배치):
  - 정준 입력:
    `#v1,bala2-v1,a3f91c20,42\n12050,N,-1.23,-1.10,-1.18,0.45,100,5002,0,0,0,0\n12070,N,-1.21,-1.08,-1.17,0.32,100,5002,0,0,0,0`
  - 기대 `<auth>`:
    `hmac256:c906868fa8b97c02fa1845125cfbddc659f8127b4dcac0552e51434b4059f14b`
- 표본 2 (`nan` 포함 1샘플):
  - 정준 입력:
    `#v1,bala2-v1,a3f91c20,0\n1000,W,nan,0.00,nan,0.12,75,0,0,0,0,0`
  - 기대 `<auth>`:
    `hmac256:89b6bb906513fdb92f7710e850b47c6f139130dd79dbe53d051053573e7a497b`

---

## 5. 시크릿 연계 규칙

- **펌웨어 (`balancing-robot-v1`)**:
  - `firmware/balance/src/wifi_secrets.example.h`에 `#define TELEMETRY_HMAC_KEY ""` 예시 추가.
  - 실제 값은 git 제외 파일인 `firmware/balance/src/wifi_secrets.h`에만 두며, `net_task.cpp`에서 `TELEMETRY_HMAC_KEY`를 `telemetryFormatBatch`에 전달한다.
- **수신기 (`agent-job-scheduler`)**:
  - 시크릿 키 이름: `robot_telemetry_hmac` (자식 환경변수 `ROBOT_TELEMETRY_HMAC`).
  - `services.secret_client.read_secret`과 `CachedSecret`(60초 재시도, `__repr__` 은닉)을 사용하며, 시크릿 파일이나 모듈을 직접 열지 않는다.

---

## 6. 빌더에게 맡기는 사항 (Left to the Builder)

- `hmac_sha256.cpp` 내부의 32비트 회전·라운드 상수 테이블 구현 세부 형태.
- `CachedSecret` 내부 타임스탬프 관리 세부 구현(`webhook/secret_reader.py` 패턴 준용).
