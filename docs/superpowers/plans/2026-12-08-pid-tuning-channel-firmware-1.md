# 실행 중 PID 계수 변경 통로 및 노트북 CLI (펌웨어 측) 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

- **Jira:** `SCRUM-363`
- **계획 라벨:** `plan-balancing-robot`
- **회차:** 1 (서버·대시보드 측 계획: `docs/superpowers/plans/2026-12-08-pid-tuning-channel-server-1.md`)

**Goal:** Bala2 Fire 펌웨어에 HMAC-SHA256 양방향 UDP(`#cmd1`/`#ack1`) 및 벤치용 시리얼(`pid ...`) 기반 실행 중 PID 계수(`kp`, `ki`, `kd`, `target_deg`) 변경·NVS 저장 통로를 추가하고, 노트북에서 홈서버 대시보드 API를 호출하는 `python tools.py tune ...` CLI를 제공한다.

**Architecture:** 하드웨어 의존이 없는 순수 C++ 모듈(`pid_params`, `pid_protocol`)이 파라미터 범위 검증, `#cmd1`/`#ack1` HMAC-SHA256 검증·서명, 단조 증가 `cmd_seq`·멱등 재시도, 시리얼 명령 파싱을 담당한다. RTOS 계층(`pid_store`, `shared_state`, `pid_service`)은 `netTask`(UDP)와 `uiTask`(시리얼)의 변경 요청을 FreeRTOS 뮤텍스로 직렬화하고, 모터 정지 상태에서만 NVS(`"balpid"`) 저장을 허용하며, Core 1 `controlTask`는 스핀락으로 `PidParams` 스냅샷만 읽어 지터 영향을 0으로 유지한다. 노트북 CLI(`tools/tune.py`)는 표준 라이브러리(`urllib.request`)만으로 `/api/robot/params`를 호출한다.

**Tech Stack:** C++11/17, PlatformIO (`bala2fire` ESP32 / `native` Unity), ESP32 Arduino `Preferences`·`WiFiUDP`·FreeRTOS, Python 3.11+ 표준 라이브러리 (`tools.py`, `tools/tune.py`, `pytest`).

**Spec:** `docs/superpowers/specs/2026-12-08-pid-tuning-channel-design.md`

## Global Constraints

- **공개 레포·시크릿 보호:** `firmware/balance/src/wifi_secrets.h`는 절대 읽거나 커밋하지 않는다. `wifi_secrets.h`가 없거나 `TELEMETRY_HMAC_KEY`가 비어 있어도 `python tools.py build balance`가 통과해야 하며, 빈 키 상태에서는 모든 `#cmd1` 패킷을 무시(fail-closed)한다.
- **순수 C++ 분리:** `pid_params.{h,cpp}`와 `pid_protocol.{h,cpp}`는 `Arduino.h`, `M5Unified.h`, FreeRTOS 헤더를 include하지 않는다(`pio test -e native` 호환).
- **동적 할당 금지:** 펌웨어 신규 코드에서 `malloc`, `new`, `std::string`, Arduino `String`을 쓰지 않고 고정 크기 버퍼만 사용한다.
- **Core 1 실시간성·안전 불변:** `controlTask`에서 네트워크·시리얼·NVS·긴 뮤텍스를 절대 쓰지 않는다. 기존 `motor_safety`(`SCRUM-362`), USB 모터 차단(`SCRUM-372`), B 유선 모드(`SCRUM-370`), 시리얼 `t=...` 기존 키·순서, `#v1` 텔레메트리 포맷을 깨뜨리지 않는다.
- **모터 동작 중 NVS 저장 금지:** `sharedReadControl()` 기준 `safetyAllow || motorL != 0 || motorR != 0`이면 `save`를 `motors_running`으로 거부한다.
- **도구 규칙:** `tools.py`와 `tools/tune.py`는 외부 패키지 없이 파이썬 표준 라이브러리만 사용한다.
- **테스트 시크릿 스캐너 주의:** 테스트 더미 키 상수 이름에 `SECRET`을 넣지 않는다(`DUMMY_HMAC_KEY = "test-key-363"` 사용).
- **주석·줄바꿈:** 한국어 주석, LF 줄바꿈.
- **검사 명령:** `pio test -d firmware/balance -e native`, `python tools.py build balance`, `pytest -q tests`.

## 실제 표본

- **테스트 전용 더미 키 (`DUMMY_HMAC_KEY`):** `"test-key-363"`
- **표본 1 (`#cmd1` `set`):**
  - 정준: `#cmd1,bala2-v1,a3f91c20,1,set,kp=12.5000;ki=0.1000;kd=0.4500;target_deg=-0.3000`
  - 전체: `#cmd1,bala2-v1,a3f91c20,1,set,kp=12.5000;ki=0.1000;kd=0.4500;target_deg=-0.3000,hmac256:dab3f1d743a81d0db87c5258ff45ec598397cfbd95e3450cf9da36b5a56aee20`
- **표본 2 (`#cmd1` `save`):**
  - 정준: `#cmd1,bala2-v1,a3f91c20,2,save,-`
  - 전체: `#cmd1,bala2-v1,a3f91c20,2,save,-,hmac256:733c66130beb21069f29d55c937f00a33ce9cd06c84f2e03e23b44e3ac63fa59`
- **표본 3 (`#ack1` `ok`):**
  - 정준: `#ack1,bala2-v1,a3f91c20,1,ok,-,15200,1,0,12.5000,0.1000,0.4500,-0.3000`
  - 전체: `#ack1,bala2-v1,a3f91c20,1,ok,-,15200,1,0,12.5000,0.1000,0.4500,-0.3000,hmac256:a6f3e36c654f6d36cc234582a08c8f2a4aa1dd5a11f4a54afe7620dc169cc154\n`

## Review Focus

1. **원자적 부분 `set` 실패 시 상태 불변:** `kp=10;kd=999`처럼 앞 필드가 유효하고 뒤 필드가 범위 초과인 경우 `kp`까지 바뀌지 않고 기존 `PidParams`와 `revision`이 그대로 유지되는지(Task 1 단위 테스트).
2. **빈 키 fail-closed 및 `boot_id`·`cmd_seq` 리플레이 차단:** `hmacKey`가 `nullptr`/빈 문자열이면 모든 `#cmd1` 거부, `boot_id` 불일치 거부, `cmd_seq == 0` 또는 `< lastAcceptedCmdSeq` 거부, 동일 `cmd_seq`에 다른 페이로드 거부, 동일 `cmd_seq`·동일 페이로드는 부작용 없이 캐시된 ACK만 재송신하는지(Task 1 단위 테스트).
3. **중복 키·비정상 실수 표기 거부:** `kp=1;kp=2`, `kp=nan`, `kp=inf`, `kp=1.2abc`, 빈 `set` 페이로드(`-` 또는 `""`)가 `invalid_param`으로 거부되는지(Task 1 단위 테스트).
4. **모터 동작 중 `save` 차단 및 시리얼 버퍼 오버플로 안전:** 모터가 도는 중 `save` 시 NVS를 쓰지 않고 `motors_running`을 반환하며, 128B를 넘는 시리얼 입력 줄이 잘린 명령으로 오해되지 않고 폐기되는지(Task 1·2).
5. **CLI 오류 코드·URL 우선순위·무시크릿:** `tools/tune.py`가 `--url` > `ROBOT_DASHBOARD_URL` > `https://dash.golony.dev` 순서를 지키고, HTTP `400/409/503/504`·연결 실패에서 비0 종료 코드와 명확한 한국어 메시지를 출력하는지(Task 3 단위 테스트).

---

### 작업 1: 순수 C++ `pid_params`·`pid_protocol` 구현 및 PC 단위 테스트

**Files:**
- Create: `firmware/balance/src/pid_params.h`
- Create: `firmware/balance/src/pid_params.cpp`
- Create: `firmware/balance/src/pid_protocol.h`
- Create: `firmware/balance/src/pid_protocol.cpp`
- Modify: `firmware/balance/platformio.ini`
- Create: `firmware/balance/test/test_pid_tuning/test_main.cpp`

**Interfaces:**
- Consumes:
  - `firmware/balance/src/hmac_sha256.h`: `hmacSha256`, `bytesToLowerHex`, `constantTimeEqual`, `kSha256DigestBytes`, `kSha256HexChars`
- Produces:
  - `firmware/balance/src/pid_params.h`:
    - `constexpr float kPidKpMin = 0.0f, kPidKpMax = 200.0f;`
    - `constexpr float kPidKiMin = 0.0f, kPidKiMax = 100.0f;`
    - `constexpr float kPidKdMin = 0.0f, kPidKdMax = 50.0f;`
    - `constexpr float kPidTargetDegMin = -10.0f, kPidTargetDegMax = 10.0f;`
    - `struct PidParams { float kp; float ki; float kd; float targetDeg; uint32_t revision; bool persisted; };`
    - `struct PidPatch { bool hasKp; float kp; bool hasKi; float ki; bool hasKd; float kd; bool hasTargetDeg; float targetDeg; };`
    - `enum class PidError { None, InvalidParam, OutOfRange, MotorsRunning, NvsError, UnknownOp };`
    - `const char* pidErrorName(PidError err);` (`"-"`, `"invalid_param"`, `"out_of_range"`, `"motors_running"`, `"nvs_error"`, `"unknown_op"`)
    - `PidParams pidParamsDefault();`
    - `bool pidParamsValuesValid(const PidParams& p);`
    - `PidError pidParamsApplyPatch(PidParams& current, const PidPatch& patch);` (유효하면 수정·`revision++`·`persisted = false`, 실패 시 `current` 불변)
    - `void pidParamsReset(PidParams& current);` (`0,0,0,0`, `revision++`, `persisted = false`)
  - `firmware/balance/src/pid_protocol.h`:
    - `constexpr size_t kPidMaxPacketBytes = 512;`
    - `constexpr size_t kPidMaxPayloadBytes = 128;`
    - `enum class PidOp { Get, Set, Save, Reset };`
    - `struct PidCommand { uint32_t cmdSeq; PidOp op; PidPatch patch; char rawPayload[kPidMaxPayloadBytes]; };`
    - `enum class PidCmdParseResult { Ok, Ignored, BadAuth, BadSession, Replay, InvalidFormat, UnknownOp, InvalidParam, OutOfRange };`
    - `struct PidCmdTracker { uint32_t lastSeq; PidOp lastOp; char lastPayload[kPidMaxPayloadBytes]; bool lastOk; PidError lastErr; };`
    - `void pidCmdTrackerInit(PidCmdTracker& tracker);`
    - `enum class PidCmdDisposition { Execute, ReplayAck, Drop };`
    - `PidCmdDisposition pidCmdTrackerCheck(const PidCmdTracker& tracker, uint32_t seq, PidOp op, const char* rawPayload);`
    - `void pidCmdTrackerRecord(PidCmdTracker& tracker, uint32_t seq, PidOp op, const char* rawPayload, bool ok, PidError err);`
    - `PidCmdParseResult pidParseVerifiedCommand(const char* raw, size_t rawLen, const char* expectedDeviceId, const char* expectedBootId, const char* hmacKey, PidCommand& out);`
    - `size_t pidFormatAck(char* out, size_t outSize, const char* deviceId, const char* bootId, uint32_t cmdSeq, bool ok, PidError err, uint32_t tMs, const PidParams& params, const char* hmacKey);`
    - `enum class SerialPidParseResult { NotPid, Ok, InvalidSyntax, InvalidParam, OutOfRange };`
    - `SerialPidParseResult pidParseSerialLine(const char* line, PidOp& opOut, PidPatch& patchOut);`

- [ ] **Step 1: 실패 테스트 작성 (`firmware/balance/test/test_pid_tuning/test_main.cpp` 및 `platformio.ini`)**
  - `platformio.ini`의 `[env:native]` `build_src_filter`에 `+<pid_params.cpp> +<pid_protocol.cpp>` 추가.
  - Unity 테스트 작성 (`DUMMY_HMAC_KEY = "test-key-363"`):
    - `test_default_and_bounds_validation` (경계값 통과, 음수 `kp`/`ki`/`kd`·상한 초과·`target_deg` ±10 초과·`NAN`/`INF` 거부)
    - `test_partial_patch_is_atomic_on_error` (`kp=10` + `kd=999` 적용 시 `OutOfRange` 반환 및 기존 `kp`·`revision` 불변)
    - `test_parse_cmd_golden_vectors_set_and_save` (표본 1·2 통과 및 필드 값 확인)
    - `test_parse_cmd_fail_closed_when_key_empty_or_wrong_hmac` (`nullptr`/`""`/1글자 변조 거부)
    - `test_parse_cmd_rejects_wrong_device_or_boot_id_or_zero_seq`
    - `test_parse_cmd_rejects_duplicate_key_nan_inf_trailing_garbage_empty_set` (Review Focus 3)
    - `test_tracker_monotonic_and_idempotent_retry` (`seq=1` 실행 → `seq=1` 동일 페이로드 `ReplayAck` → `seq=1` 다른 페이로드 `Drop` → `seq=0` `Drop` → `seq=2` `Execute`)
    - `test_format_ack_matches_golden_vector_and_buffer_guard` (표본 3 바이트 단위 완전 일치, 버퍼 부족 시 `0` 반환 + `out[0] = '\0'`)
    - `test_parse_serial_line_get_set_save_reset_and_errors` (`pid get`, `pid set kp=12.5 target_deg=-0.3`, `pid save`, `pid reset`, 비-`pid` 줄은 `NotPid`, 잘못된 인자 거부)

- [ ] **Step 2: 테스트 실패 확인**
  - Run: `pio test -d firmware/balance -e native`
  - Expected: `pid_params.h` / `pid_protocol.h` 미존재로 컴파일 실패.

- [ ] **Step 3: `pid_params.{h,cpp}` 및 `pid_protocol.{h,cpp}` 구현**
  - `pid_params.cpp`: `isfinite()` + 범위 체크 + 원자적 패치 적용(`revision++`, `persisted = false`).
  - `pid_protocol.cpp`:
    - `#cmd1` 파싱 시 끝 `\r\n`/`\n` 제거, 제어문자 거부, 쉼표로 정확히 7필드 분리, `hmacKey` 비어 있으면 즉시 `BadAuth`, 마지막 쉼표 앞까지를 정준 입력으로 `hmacSha256` 계산 후 `constantTimeEqual` 검증.
    - 서명·`deviceId`·`bootId`·`cmdSeq > 0` 통과 시 `out.cmdSeq`와 `out.rawPayload`를 먼저 채운 뒤 `op`·페이로드를 검증한다(`UnknownOp`/`InvalidParam`/`OutOfRange`를 돌려줄 때도 `net_task`가 해당 `cmdSeq`로 서명된 `#ack1,...,err,<detail>,...`을 회신할 수 있게 한다). `set`은 `;` 구분 `k=v`, 중복 키 및 비숫자 꼬리 문자 거부, `strtof` 결과 `isfinite` 및 범위 검증.
    - `#ack1` 조립 시 `%.4f`로 `kp,ki,kd,target_deg` 포맷, `hmacKey`가 비어 있으면 `0` 반환(fail-closed), 정준 메시지 서명 후 끝에 `\n` 부착.
    - `pidParseSerialLine`: 공백 구분 토큰 파싱(`pid get`, `pid set k=v ...`, `pid save`, `pid reset`).

- [ ] **Step 4: 단위 테스트 통과 확인**
  - Run: `pio test -d firmware/balance -e native`
  - Expected: `test_motor_safety`(19개), `test_telemetry_hmac`(8개), `test_pid_tuning` 전체 PASS.

- [ ] **Step 5: 커밋**
  - `git add firmware/balance/platformio.ini firmware/balance/src/pid_params.h firmware/balance/src/pid_params.cpp firmware/balance/src/pid_protocol.h firmware/balance/src/pid_protocol.cpp firmware/balance/test/test_pid_tuning/test_main.cpp`
  - `git commit -m "[SCRUM-363] 순수 C++ PID 파라미터 검증·양방향 UDP 프로토콜 및 단위 테스트 추가"`

---

### 작업 2: 펌웨어 NVS 저장·스레드 안전 서비스·`netTask` 양방향 UDP·시리얼 명령 통합

**Files:**
- Create: `firmware/balance/src/pid_store.h`
- Create: `firmware/balance/src/pid_store.cpp`
- Create: `firmware/balance/src/pid_service.h`
- Create: `firmware/balance/src/pid_service.cpp`
- Modify: `firmware/balance/src/shared_state.h`
- Modify: `firmware/balance/src/shared_state.cpp`
- Modify: `firmware/balance/src/net_task.h`
- Modify: `firmware/balance/src/net_task.cpp`
- Modify: `firmware/balance/src/main.cpp`

**Interfaces:**
- Consumes:
  - Task 1의 `pid_params.h`, `pid_protocol.h`
  - `shared_state.h`: `sharedReadControl()`, `ControlSnapshot`
- Produces:
  - `shared_state.h`:
    - `void sharedPublishPidParams(const PidParams& params);`
    - `PidParams sharedReadPidParams();`
  - `pid_store.h`:
    - `bool loadPidParams(PidParams& out);` (네임스페이스 `"balpid"`, version `1`, 범위 검증 통과 시 `persisted = true`, `revision = 0`)
    - `bool savePidParams(const PidParams& p);`
  - `pid_service.h`:
    - `enum class PidLoadSource { Default, Stored };`
    - `PidLoadSource pidServiceInit();` (부팅 시 `setup()`에서 1회 호출, NVS 로드 → `sharedPublishPidParams`)
    - `struct PidExecResult { bool ok; PidError err; PidParams params; };`
    - `PidExecResult pidServiceExecute(PidOp op, const PidPatch& patch);` (FreeRTOS 뮤텍스로 `netTask`·`uiTask` 직렬화; `Save` 시 `sharedReadControl()`의 `safetyAllow || motorL != 0 || motorR != 0`이면 `MotorsRunning` 거부)
  - `net_task.h`:
    - `NetStatus`에 `uint32_t rxCmds; uint32_t rxCmdInvalid;` 추가.

- [ ] **Step 1: `pid_store.{h,cpp}` 및 `shared_state.{h,cpp}` 구현**
  - `pid_store.cpp`: `cal_store.cpp` 패턴 준용(`Preferences`, `"balpid"`, `ver=1`, 저장 구조체는 `float kp, ki, kd, targetDeg` 4필드만 저장하고 로드 시 `pidParamsValuesValid` 검증).
  - `shared_state.{h,cpp}`: `portMUX_TYPE` 스핀락으로 `sharedPublishPidParams` / `sharedReadPidParams` 추가(`sharedStateInit`에서 기본값 초기화).

- [ ] **Step 2: `pid_service.{h,cpp}` 구현**
  - 내부 `SemaphoreHandle_t pidMutex` + 현재 `PidParams current`.
  - `pidServiceExecute(op, patch)`:
    - `Get`: 현재 `current` 반환.
    - `Set`: `pidParamsApplyPatch(current, patch)` → 성공 시 `sharedPublishPidParams(current)`.
    - `Reset`: `pidParamsReset(current)` → `sharedPublishPidParams(current)`.
    - `Save`: `sharedReadControl()`로 `safetyAllow || motorL != 0 || motorR != 0` 확인 → 동작 중이면 `MotorsRunning` 반환; 정지 중이면 `savePidParams(current)` 호출, 성공 시 `current.persisted = true` 및 `sharedPublishPidParams(current)`, 실패 시 `NvsError`.

- [ ] **Step 3: `net_task.{h,cpp}` 양방향 UDP `#cmd1`/`#ack1` 연결**
  - `NetState::Connected` 루프에서 틱당 최대 4개까지 `const int pktSize = udp.parsePacket();` 논블로킹 폴링.
  - `pktSize <= 0`이면 종료. `pktSize > kPidMaxPacketBytes`이면 버리고 `++rxCmdInvalid`.
  - 고정 버퍼 `char rxBuf[kPidMaxPacketBytes + 1]`로 읽어 `pidParseVerifiedCommand(..., TELEMETRY_DEVICE_ID, bootId, TELEMETRY_HMAC_KEY, cmd)` 호출.
  - 형식 오류(`InvalidParam`/`OutOfRange`/`UnknownOp`이되 서명·세션·단조 순번 통과한 경우)와 정상 명령 모두 `PidCmdTracker`로 `Execute`/`ReplayAck`/`Drop` 판정:
    - `Execute`: `pidServiceExecute(cmd.op, cmd.patch)` 실행 후 `pidCmdTrackerRecord` → `pidFormatAck` → `udp.beginPacket(udp.remoteIP(), udp.remotePort())`로 전송, `++rxCmds`.
    - `ReplayAck`: 부작용 없이 `sharedReadPidParams()`와 캐시된 `(lastOk, lastErr)`로 `pidFormatAck` 재전송.
    - `Drop` 또는 인증/세션 실패: 응답 없이 `++rxCmdInvalid`.
  - `NetState::Disabled` 전환이나 재연결 시 `bootId`는 유지되므로 `PidCmdTracker`는 유지한다(부팅 동안 `cmd_seq` 단조성 보존).

- [ ] **Step 4: `main.cpp` 연결 (`setup`, `controlTask`, `uiTask` 시리얼 명령)**
  - `setup()`: `sharedStateInit` 직후 `pidServiceInit()` 호출 및 `Serial.printf("pid: kp=%.4f ki=%.4f kd=%.4f target_deg=%.4f source=%s\n", ...)` 출력.
  - `controlTask`: 50Hz 모터 분기 앞(또는 제어 틱)에서 `const PidParams pid = sharedReadPidParams(); (void)pid;` 읽기 연결(`SCRUM-364` 각도 PID 투입 자리 주석 명시, 모터 동작은 기존과 100% 동일).
  - `uiTask`:
    - 논블로킹 시리얼 줄 리더(`char lineBuf[128]`, `size_t lineLen`, `bool lineOverflow`): `\n`/`\r`를 만날 때까지 `Serial.available()` 소비, 128B 초과 시 `lineOverflow = true`로 해당 줄을 끝까지 버린 뒤 다음 줄부터 정상 처리(Review Focus 4).
    - `pidParseSerialLine`가 `NotPid`가 아니면 `pidServiceExecute` 실행 후 `pid: ok rev=%lu kp=%.4f ki=%.4f kd=%.4f target_deg=%.4f persisted=%d\n` 또는 `pid: err reason=%s\n` 출력.
  - `net:` 1초 시리얼 줄 맨 끝에 `rx_cmd=%lu rx_inv=%lu` 추가.

- [ ] **Step 5: 단위 테스트 및 ESP32 타깃 빌드 검증**
  - Run: `pio test -d firmware/balance -e native`
  - Expected: 전체 PASS.
  - Run: `python tools.py build balance`
  - Expected: 종료 코드 `0`, `bala2fire` 빌드 성공.

- [ ] **Step 6: 커밋**
  - `git status -sb`로 `wifi_secrets.h` 미포함 확인 후 커밋: `[SCRUM-363] 펌웨어 PID NVS 저장·양방향 UDP 명령·시리얼 벤치 명령 통합`

---

### 작업 3: 노트북 CLI (`tools/tune.py` + `tools.py` 등록) 및 단위 테스트

**Files:**
- Create: `tools/tune.py`
- Modify: `tools.py`
- Create: `tests/test_tune.py`
- Modify: `tests/test_tools.py`

**Interfaces:**
- Consumes:
  - 홈서버 대시보드 `POST /api/robot/params` (JSON: `{"action": "get"|"set"|"save"|"reset", "params"?: {...}, "source": "cli"}`, 응답 `200`: `{"ok": true, "rev": int, "persisted": bool, "params": {"kp": float, "ki": float, "kd": float, "target_deg": float}}`, 오류: `{"error": str}`)
- Produces:
  - `tools/tune.py`:
    - `DEFAULT_DASHBOARD_URL = "https://dash.golony.dev"`
    - `DASHBOARD_URL_ENV = "ROBOT_DASHBOARD_URL"`
    - `def resolve_url(cli_url: str | None, environ: Mapping[str, str] | None = None) -> str`
    - `def main(argv: list[str] | None = None, *, environ: Mapping[str, str] | None = None, stdout: TextIO | None = None, stderr: TextIO | None = None) -> int`
  - `tools.py`: `TOOLS["tune"]` 등록 (`python tools.py tune <get|set|save|reset> ...`).

- [ ] **Step 1: 실패 테스트 작성 (`tests/test_tune.py` 및 `tests/test_tools.py`)**
  - `tests/test_tune.py` (로컬 `ThreadingHTTPServer` 목 서버 사용):
    - `test_resolve_url_priority` (`--url` > `ROBOT_DASHBOARD_URL` > `https://dash.golony.dev`, 끝 `/` 정규화)
    - `test_tune_get_posts_cli_action_and_formats_output` (`POST /api/robot/params` 본문 `{"action": "get", "source": "cli"}`, `Content-Type: application/json`, 출력에 `rev`, `kp`, `ki`, `kd`, `target_deg`, `[RAM]`/`[NVS]` 포함, 종료 코드 `0`)
    - `test_tune_set_partial_and_full_params` (`--kp 12.5 --target-deg -0.3` → `params`에 지정한 키만 전달; 키 없이 `tune set` 호출 시 종료 코드 `2`)
    - `test_tune_save_and_reset` (`action: "save"` / `"reset"`)
    - `test_tune_rejects_nan_inf_client_side` (`--kp nan` → 서버 호출 전 종료 코드 `2`)
    - `test_tune_maps_server_error_codes_to_nonzero_exit` (`400`, `409 motors_running`, `503 robot_offline`, `504 ack_timeout`, 연결 불가 → 종료 코드 `1`, stderr에 한국어 안내)
  - `tests/test_tools.py`: `tools.py list`에 `tune` 표시 및 `tools.py tune ...` 위임 호출 테스트 추가.

- [ ] **Step 2: 테스트 실패 확인**
  - Run: `pytest -q tests`
  - Expected: `tools/tune.py` 미존재 또는 `tune` 미등록으로 FAIL.

- [ ] **Step 3: `tools/tune.py` 구현 및 `tools.py` 등록**
  - `tools/tune.py`: `argparse` 서브커맨드(`get`, `set`, `save`, `reset`), `--url`, `--timeout`(기본 3.0초), `urllib.request.Request(..., method="POST", headers={"Content-Type": "application/json"})` 사용. `allow_nan=False`로 JSON 직렬화.
  - `tools.py`: `TOOLS["tune"] = Tool("tune", "실행 중 PID 계수 조회·변경·저장: tune <get|set|save|reset> [...]", _run_tune)` 추가(`sys.executable, str(ROOT / "tools" / "tune.py"), *args` 실행).

- [ ] **Step 4: 테스트 통과 확인**
  - Run: `pytest -q tests`
  - Expected: 전체 PASS.

- [ ] **Step 5: 커밋**
  - `git add tools.py tools/tune.py tests/test_tune.py tests/test_tools.py`
  - `git commit -m "[SCRUM-363] 노트북 PID 튜닝 CLI(tools.py tune) 및 단위 테스트 추가"`
