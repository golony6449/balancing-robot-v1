# 텔레메트리 UDP 패킷 HMAC-SHA256 서명(펌웨어) 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

- **Jira:** `SCRUM-394`
- **계획 라벨:** `plan-balancing-robot`
- **회차:** 1 (수신기 측 계획: `agent-job-scheduler/docs/superpowers/plans/2026-12-06-robot-telemetry-hmac-1.md`)

**Goal:** `wifi_secrets.h`의 `TELEMETRY_HMAC_KEY`가 설정되어 있으면 UDP v1 텔레메트리 패킷 헤더 `<auth>`에 `hmac256:<64자리 소문자 hex>` 서명을 실어 보내고, 순수 C++ 단위 테스트로 RFC 4231 및 서버 교차 검증 벡터 일치를 증명한다.

**Architecture:** 하드웨어 의존이 없는 순수 C++ 모듈 `hmac_sha256.{h,cpp}`가 스트리밍 SHA-256·HMAC-SHA256 및 상수 시간 비교를 제공하고, `telemetry_packet.{h,cpp}`가 샘플 버퍼 재포맷 없이 정준 메시지(`#v1,device,boot,seq\n<samples>`)에 대한 서명을 계산해 패킷을 조립한다. Core 0의 `net_task.cpp`만 `TELEMETRY_HMAC_KEY`를 전달하므로 Core 1(200Hz) 제어 루프는 전혀 영향을 받지 않는다.

**Tech Stack:** C++11/17 (표준 `<stdint.h>`, `<stddef.h>`, `<string.h>`), PlatformIO `m5stack-fire` 및 `native`(Unity 단위 테스트).

**Spec:** `docs/superpowers/specs/2026-12-06-telemetry-hmac-design.md`

## Global Constraints

- **공개 레포·시크릿 보호:** `firmware/balance/src/wifi_secrets.h`는 절대 읽거나 커밋하지 않는다. `wifi_secrets.example.h`에는 빈 문자열(`#define TELEMETRY_HMAC_KEY ""`)만 넣는다. `wifi_secrets.h`가 없거나 `TELEMETRY_HMAC_KEY`가 정의되지 않은 상태에서도 빌드(`pio run -d firmware/balance`)가 통과해야 한다.
- **순수 C++ 분리:** `hmac_sha256.{h,cpp}`와 `telemetry_packet.{h,cpp}`는 `Arduino.h`, `M5Unified.h`, FreeRTOS 헤더를 include하지 않는다(`pio test -e native` 호환).
- **동적 할당 금지:** `malloc`, `new`, `std::string`, Arduino `String`을 사용하지 않고 고정 크기 배열과 스트리밍 컨텍스트만 사용한다. `netTask` 스택(6144B) 부담을 줄이기 위해 큰 중복 버퍼를 두지 않는다.
- **안전 규칙 불변:** `motor_safety.*`, `main.cpp`, `bala_motor.*` 등 모터·전원·버튼 관련 파일은 건드리지 않는다.
- **주석·줄바꿈:** 한국어 주석, LF 줄바꿈.
- **검사 명령:** `pio test -d firmware/balance -e native` 및 `python tools.py build balance`.

## 실제 표본

- **RFC 4231 Test Case 2:**
  - `key = "Jefe"` (4B), `msg = "what do ya want for nothing?"` (28B)
  - 기대 hex: `5bdcc146bf60754e6a042426089575c75a003f089d2739839dec58b964ec3843`
- **RFC 4231 Test Case 6 (블록 크기 64B 초과 키 → 키 해싱 경로):**
  - `key = 0xaa` 131바이트, `msg = "Test Using Larger Than Block-Size Key - Hash Key First"` (54B)
  - 기대 hex: `60e431591ee0b67f0d8a26aacbf5b77f8e0bc6213728c5140546040f0ee37f54`
- **프로토콜 v1 골든 벡터 1 (테스트용 더미 키 `"test-shared-secret-394"`, 2샘플):**
  ```text
  #v1,bala2-v1,a3f91c20,42,hmac256:c906868fa8b97c02fa1845125cfbddc659f8127b4dcac0552e51434b4059f14b
  12050,N,-1.23,-1.10,-1.18,0.45,100,5002,0,0,0,0
  12070,N,-1.21,-1.08,-1.17,0.32,100,5002,0,0,0,0
  ```
- **프로토콜 v1 골든 벡터 2 (테스트용 더미 키 `"test-shared-secret-394"`, `NAN` 포함 1샘플):**
  ```text
  #v1,bala2-v1,a3f91c20,0,hmac256:89b6bb906513fdb92f7710e850b47c6f139130dd79dbe53d051053573e7a497b
  1000,W,nan,0.00,nan,0.12,75,0,0,0,0,0
  ```

## Review Focus

1. **64바이트 초과 비밀키 처리:** HMAC-SHA256에서 `keyLen > 64`일 때 키를 먼저 SHA-256(32B)으로 줄인 뒤 ipad/opad를 적용하는지(RFC 4231 Case 6 단위 테스트로 고정).
2. **정준 메시지 끝 개행 제외:** 서명 입력은 `#v1,<deviceId>,<bootId>,<pktSeq>\n<sample_1>\n...<sample_n>`으로 마지막 샘플 뒤의 `\n`은 서명 입력에서 제외하고, 실제 전송 패킷 끝에는 `\n`이 붙는지(골든 벡터 1·2 전체 문자열 일치로 검증).
3. **빈 키·NULL 키 하위 호환:** `hmacKey == nullptr` 또는 `hmacKey[0] == '\0'`일 때 `<auth>`가 `-`로 출력되어 시크릿 없는 환경과 기존 호출부를 깨뜨리지 않는지.
4. **버퍼 경계 및 1024B 상한 안전:** 72자 `hmac256:<hex>`가 들어간 뒤에도 `outSize`가 부족하거나 총 길이가 `kTelemetryMaxPacketBytes`(1024)를 넘으면 `out[0] = '\0'`으로 비우고 `0`을 반환하는지.
5. **기존 안전 게이트 단위 테스트 공존:** `platformio.ini`의 `[env:native]`에서 `test_motor_safety`(19개)와 새 `test_telemetry_hmac`이 모두 빌드·통과하는지.

---

### 작업 1: 순수 C++ HMAC-SHA256, 패킷 서명 조립, `net_task` 연결 및 단위 테스트

**Files:**
- Create: `docs/superpowers/specs/2026-12-06-telemetry-hmac-design.md`
- Create: `docs/superpowers/plans/2026-12-06-telemetry-hmac-1.md`
- Create: `firmware/balance/src/hmac_sha256.h`
- Create: `firmware/balance/src/hmac_sha256.cpp`
- Modify: `firmware/balance/src/telemetry_packet.h`
- Modify: `firmware/balance/src/telemetry_packet.cpp`
- Modify: `firmware/balance/src/wifi_secrets.example.h`
- Modify: `firmware/balance/src/net_task.cpp`
- Modify: `firmware/balance/platformio.ini`
- Create: `firmware/balance/test/test_telemetry_hmac/test_main.cpp`

**Interfaces:**
- Produces:
  - `firmware/balance/src/hmac_sha256.h`:
    - `constexpr size_t kSha256BlockBytes = 64;`
    - `constexpr size_t kSha256DigestBytes = 32;`
    - `constexpr size_t kSha256HexChars = 64;`
    - `struct Sha256Ctx { uint32_t state[8]; uint64_t totalBits; uint8_t buf[kSha256BlockBytes]; size_t bufLen; };`
    - `void sha256Init(Sha256Ctx& ctx);`
    - `void sha256Update(Sha256Ctx& ctx, const uint8_t* data, size_t len);`
    - `void sha256Final(Sha256Ctx& ctx, uint8_t out[kSha256DigestBytes]);`
    - `struct HmacSha256Ctx { Sha256Ctx inner; Sha256Ctx outer; };`
    - `void hmacSha256Init(HmacSha256Ctx& ctx, const uint8_t* key, size_t keyLen);`
    - `void hmacSha256Update(HmacSha256Ctx& ctx, const uint8_t* data, size_t len);`
    - `void hmacSha256Final(HmacSha256Ctx& ctx, uint8_t out[kSha256DigestBytes]);`
    - `void hmacSha256(const uint8_t* key, size_t keyLen, const uint8_t* msg, size_t msgLen, uint8_t out[kSha256DigestBytes]);`
    - `void bytesToLowerHex(const uint8_t* bytes, size_t len, char* outHex);` (`len * 2 + 1` 크기에 소문자 hex + NUL 기록)
    - `bool constantTimeEqual(const uint8_t* a, const uint8_t* b, size_t len);`
  - `firmware/balance/src/telemetry_packet.h`:
    - `size_t telemetryFormatBatch(char* out, size_t outSize, const char* deviceId, const char* bootId, uint32_t pktSeq, const TelemetrySample* samples, size_t sampleCount, const char* hmacKey = nullptr);`

- [ ] **Step 1: 실패 테스트 작성 (`firmware/balance/test/test_telemetry_hmac/test_main.cpp` 및 `platformio.ini` 필터 갱신)**
  - `platformio.ini`의 `[env:native]` `build_src_filter`에 `+<hmac_sha256.cpp> +<telemetry_packet.cpp>` 추가.
  - Unity 테스트 항목 작성:
    - `test_rfc4231_case2_short_key`
    - `test_rfc4231_case6_key_longer_than_block`
    - `test_streaming_matches_oneshot_across_chunk_boundaries` (1바이트씩 나누어 넣어도 동일 결과)
    - `test_constant_time_equal`
    - `test_format_batch_without_key_keeps_dash_auth` (`hmacKey = nullptr` 및 `""` 모두 `#v1,bala2-v1,a3f91c20,42,-\n...`)
    - `test_format_batch_matches_golden_vector_two_samples` (표본 1과 바이트 단위 완전 일치)
    - `test_format_batch_matches_golden_vector_nan_sample` (표본 2와 바이트 단위 완전 일치)
    - `test_format_batch_fails_safely_when_buffer_too_small_for_hmac` (`outSize` 부족 시 `0` 반환 및 `out[0] == '\0'`)

- [ ] **Step 2: 테스트 실패 확인**
  - Run: `pio test -d firmware/balance -e native`
  - Expected: `hmac_sha256.h` 미존재 또는 심볼 미정의로 빌드 실패.

- [ ] **Step 3: `hmac_sha256.{h,cpp}`, `telemetry_packet.{h,cpp}`, `wifi_secrets.example.h`, `net_task.cpp` 구현**
  - `hmac_sha256.cpp`: FIPS 180-4 SHA-256 및 RFC 2104 HMAC-SHA256 구현. `Final` 후 민감한 중간 버퍼(`keyBlock`, 내부 다이제스트)는 0으로 지운다.
  - `telemetry_packet.cpp`:
    - 샘플 1~5줄을 먼저 고정 버퍼 `char samplesBuf[640]`에 조립(`samplesLen`, 각 줄 끝 `\n` 포함).
    - 헤더 앞부분 `char headerPrefix[96]`에 `#v1,%s,%s,%lu` 조립.
    - `hmacKey != nullptr && hmacKey[0] != '\0'`이면 `HmacSha256Ctx`에 `headerPrefix`, `"\n"`, `samplesBuf`(길이 `samplesLen - 1`, 마지막 `\n` 제외)를 순서대로 넣어 `hmac256:<64자리 hex>`를 만들고, 아니면 `-`를 써서 `out`에 헤더 줄 + `samplesBuf`를 기록한다.
    - 총 길이가 `outSize` 이상이거나 `kTelemetryMaxPacketBytes` 초과면 `out[0] = '\0'` 후 `0` 반환.
  - `wifi_secrets.example.h`: `#define TELEMETRY_HMAC_KEY ""` 추가.
  - `net_task.cpp`: `#ifndef TELEMETRY_HMAC_KEY` → `#define TELEMETRY_HMAC_KEY ""` 폴백 선언 후 `telemetryFormatBatch(..., TELEMETRY_HMAC_KEY)` 전달.

- [ ] **Step 4: 단위 테스트 및 ESP32 타깃 빌드 검증**
  - Run: `pio test -d firmware/balance -e native`
  - Expected: `test_motor_safety`(19개)와 `test_telemetry_hmac` 전체 PASS.
  - Run: `python tools.py build balance`
  - Expected: 종료 코드 `0`, `bala2fire` 펌웨어 빌드 성공.

- [ ] **Step 5: 시크릿 미포함 확인 및 커밋**
  - Run: `git status -sb` (`wifi_secrets.h` 미추적 확인)
  - `git add` 후 `[SCRUM-394] UDP 텔레메트리 패킷 HMAC-SHA256 서명 및 native 단위 테스트 추가` 커밋.
