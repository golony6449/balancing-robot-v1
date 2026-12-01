# 4단계 1회차: Wi-Fi UDP 센서 스트리밍 펌웨어 및 지터 실측 구현 계획

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:subagent-driven-development (recommended) or superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking.

- **Jira:** `SCRUM-343` (이 레포 담당 하위 일감: `SCRUM-357`, `SCRUM-360`)
- **계획 라벨:** `plan-balancing-robot`
- **회차:** 1 (앞 단계 계획: `docs/superpowers/plans/2026-11-30-rtos-tasks-1.md`, 서버 측 계획: `agent-job-scheduler/docs/superpowers/plans/2026-12-01-robot-telemetry-1.md`)
- **리스크 표기:** **리스크하기 때문에 Claude가 최종 검증 진행** (Core 0/1 링 버퍼 임계구역, Wi-Fi RF 격리, USB·만충 안전 규칙 및 시크릿 gitignore 보호 점검)

**Goal:** Core 1의 200Hz 제어 주기를 막지 않고 50Hz 센서 샘플을 5개씩 묶어 LAN UDP(프로토콜 v1)로 전송하는 펌웨어(`SCRUM-357`)를 구현하고, 4가지 네트워크 상태의 제어 주기 지터를 실측(`SCRUM-360`)한다.

**Architecture:** `controlTask`(Core 1, 200Hz)는 4틱마다 `UiMeta` 스핀락 스냅샷에서 `mode`·`bat`·`jitterMaxUs`를 읽어 64슬롯 고정 크기 Drop-Oldest 링 버퍼(`telemetry_queue`)에 샘플을 논블로킹으로 넣기만 한다. `netTask`(Core 0, 우선순위 `+1`, 스택 6144B)가 비동기 Wi-Fi 상태 머신(지수 백오프 2→4→8→15초, `BtnC` 토글 시 RF 완전 OFF)을 돌며 5샘플 또는 120ms마다 `telemetry_packet` 순수 포매터로 텍스트 CSV 배치를 조립해 `WiFiUDP`로 전송한다.

**Tech Stack:** ESP32 Arduino Framework (PlatformIO `m5stack-fire`), FreeRTOS (`xTaskCreatePinnedToCore`, `portMUX_TYPE`), `WiFi` / `WiFiUDP`, `M5Unified@0.3.0`.

**Spec:** `docs/superpowers/specs/2026-11-30-wifi-streaming-design.md`

## Global Constraints

- 대상은 `firmware/balance/`와 레포 루트 `.gitignore`다. `firmware/charge-only/`와 `tools/`는 고치지 않는다.
- **컴파일까지만 한다.** DeepSeek 구현 단계에서는 기기에 굽거나 시리얼 포트를 열지 않는다(훅이 막는다).
- 검사 명령: `pio run -d firmware/balance` (레포 루트에서).
- 코드 주석은 한국어로 쓴다.
- **모터는 모드와 상관없이 항상 정지 상태(속도 0)를 유지한다.** `bala::stopMotors()` 외에 모터 보드(`0x3A`)에 속도를 쓰는 코드 경로를 만들지 않는다.
- **USB 안전 규칙(`CLAUDE.md`, `SCRUM-372`)과 유선 모드(`BtnB`, `SCRUM-370`)를 깨뜨리지 않는다.** 유선 모드(`Mode::Wired`)와 충전 모드(`Mode::Charging`)에서도 스트리밍 ON이면 평소대로 전송하되(`mode`가 `W`/`C`로 기록) 모터는 계속 정지한다.
- **공개 레포 보호:** `firmware/balance/src/wifi_secrets.h`는 절대 커밋하지 않으며 `.gitignore`에 추가한다. `#if __has_include("wifi_secrets.h")` 폴백으로 `wifi_secrets.h`가 없는 깨끗한 체크아웃에서도 `pio run -d firmware/balance`가 성공해야 한다.
- **시리얼 호환성:** 기존 `t=... mode=... ... cal=... filt=...` 상태 줄과 `jitter: n=... min_us=... avg_us=... max_us=... over=... screen=...` 줄의 키·순서를 절대 바꾸지 않는다. 네트워크 통계는 1초마다 별도 `net:` 줄로 출력한다.
- **동적 할당 금지:** `controlTask`와 `telemetry_queue`, `telemetry_packet` 경로에서 `malloc`/`new`/`Arduino String`을 사용하지 않는다. 고정 크기 `char[]`와 구조체 배열만 사용한다.
- `comp_filter.*`, `gyro_cal.*`, `cal_store.*`, `tilt.*`, `imu_reader.*`, `bala_motor.*`, `i2c_lock.*`, `jitter.*`, `mode.h`는 수정하지 않는다.

## 실제 표본

- 기존 시리얼 상태 줄(`실측`, 2026-11-30):
  ```text
  t=14794 mode=NORMAL ax=-0.012 ay=0.863 az=0.492 gx=0.24 gy=0.06 gz=-0.61 tilt=-60.33 bat=100 chg=0 motor=ok gyro=-4.07 cal=measured filt=-60.12
  ```
- 기존 지터 요약 줄(`실측`, 2026-11-30):
  ```text
  jitter: n=200 min_us=4998 avg_us=5000 max_us=5002 over=0 screen=1
  ```
- 새 네트워크 요약 줄 기대 형식(1초마다 1줄):
  ```text
  net: enabled=1 state=connected rssi=-54 tx_pkt=120 drop=0 q=2
  net: enabled=0 state=disabled rssi=0 tx_pkt=0 drop=0 q=0
  net: enabled=1 state=backoff rssi=0 tx_pkt=0 drop=50 q=0
  ```
- UDP v1 패킷 기대 형식(헤더 1줄 + 샘플 1~5줄, UTF-8, `\n` 구분, 최대 1024B):
  ```text
  #v1,bala2-v1,a3f91c20,42,-
  12050,N,-1.23,-1.10,-1.18,0.45,100,5002,0,0,0,0
  12070,N,-1.21,-1.08,-1.17,0.32,100,5002,0,0,0,0
  ```
- `tilt`/`gyro`/`filt`/`gx`가 `NAN`일 때 기대 샘플 줄(`nan` 소문자):
  ```text
  12050,W,nan,0.00,nan,0.12,75,0,0,0,0,0
  ```
- 하드웨어 사실(`실측`, `CLAUDE.md`):
  - 보드: M5Stack Bala2 Fire (ESP32, 플래시 16MB, PSRAM 없음, `COM4`, 115200bps)
  - 버튼 A/B/C: GPIO 버튼(`M5.BtnA`, `M5.BtnB`, `M5.BtnC`). `M5.update()`는 I2C를 쓰지 않는다.
  - 화면 해상도: 320×240 (`M5Canvas` 8비트 색). 센서 화면의 `GYR` 줄은 `y=160`(높이 16px → `y=176`까지), 맨 아래 안내 줄은 `y=210`이다. Wi-Fi 상태 1줄은 그 사이(`y=186`)에 배치하면 겹치지 않는다.

## Review Focus

1. **Core 1 절대 무차단:** `controlTask`가 `WiFi`/`WiFiUDP`/`I2cGuard`(배터리 읽기)를 직접 호출하지 않으며, 4틱마다 `sharedReadUiMeta()`와 `telemetryQueuePush()`만 스핀락(수 µs)으로 호출한다.
2. **링 버퍼 오버플로(Drop-Oldest) 정확성:** 64슬롯이 가득 찬 상태에서 `telemetryQueuePush()`가 호출되면 가장 오래된 원소(`tail`)를 덮어쓰고 `tail`을 전진시키며 `droppedCount`를 1 증가시킨다(읽기 포인터와 쓰기 포인터가 꼬여 `count`가 64를 넘거나 0으로 초기화되지 않는다).
3. **`wifi_secrets.h` 누락·부분 정의 폴백:** `wifi_secrets.h` 파일이 없거나 `TELEMETRY_PORT`/`TELEMETRY_DEVICE_ID`가 빠진 경우에도 컴파일되며, `WIFI_SSID` 또는 `TELEMETRY_HOST`가 비어 있으면 부팅 시 스트리밍이 `Disabled`로 시작하고 `WiFi.begin`을 호출하지 않는다.
4. **패킷 포매터 버퍼 경계 및 `NAN` 처리:** `telemetryFormatBatch()`가 `outSize`를 초과해 쓰지 않고(NUL 종료 보장, 공간 부족 시 `0` 반환), `isnan()` 값은 `"nan"`으로 출력하며, `boot_id`는 정확히 소문자 8자리 16진수(`%08lx`)다.
5. **BtnC 토글 시 RF 완전 차단 및 재연결 백오프:** 스트리밍 OFF 시 `WiFi.disconnect(true)` + `WiFi.mode(WIFI_OFF)`가 실행되고, 연결 실패 시 `WiFi.setAutoReconnect(false)` 상태에서 2초 → 4초 → 8초 → 15초 백오프로 재시도하며, 연결되지 않은 동안 큐를 비워 `controlTask`를 막지 않고 `drop` 통계만 올린다.

---

## 파일 구조

- `firmware/balance/src/shared_state.{h,cpp}` (수정): `uiTask` → `controlTask` 메타데이터(`UiMeta`: `mode`, `batteryLevel`, `lastJitterMaxUs`) 스핀락 전달 추가.
- `firmware/balance/src/telemetry_queue.{h,cpp}` (생성): 64슬롯 고정 크기 Drop-Oldest 링 버퍼(`TelemetrySample`, `TelemetryQueueStats`).
- `firmware/balance/src/telemetry_packet.{h,cpp}` (생성): 프로토콜 v1 CSV 배치 조립 순수 함수(`telemetryFormatBatch`, `modeCode`).
- `firmware/balance/src/wifi_secrets.example.h` (생성): Wi-Fi·홈서버 설정 예시 헤더(레포 커밋용).
- `.gitignore` (수정): `firmware/balance/src/wifi_secrets.h` 제외.
- `firmware/balance/src/net_task.{h,cpp}` (생성): Core 0 Wi-Fi 비동기 상태 머신, 5샘플/120ms 배치 전송, `BtnC` 제어, `NetStatus` 스냅샷.
- `firmware/balance/src/ui.{h,cpp}` (수정): `UiState`에 `NetUiInfo` 추가, 센서 화면 `y=186`에 네트워크 상태 1줄 및 하단 안내 `A:scr B:wire C:net` 표시.
- `firmware/balance/src/main.cpp` (수정): `controlTask` 50Hz 샘플 푸시, `uiTask`의 `BtnC` 토글·`UiMeta` 갱신·1초 `net:` 줄 출력, `setup()`의 `netTask` 생성.

---

## 작업

### 작업 1: 텔레메트리 큐, v1 패킷 포매터, 공유 메타데이터 구현 (`SCRUM-357` 전반)

**Files:**
- Modify: `firmware/balance/src/shared_state.h`
- Modify: `firmware/balance/src/shared_state.cpp`
- Create: `firmware/balance/src/telemetry_queue.h`
- Create: `firmware/balance/src/telemetry_queue.cpp`
- Create: `firmware/balance/src/telemetry_packet.h`
- Create: `firmware/balance/src/telemetry_packet.cpp`

**Interfaces:**
- Consumes: `Mode` (`mode.h`), `ControlSnapshot` / `JitterSummary` (`shared_state.h`)
- Produces:
  - `shared_state.h`:
    - `struct UiMeta { Mode mode; int batteryLevel; uint32_t lastJitterMaxUs; };`
    - `void sharedPublishUiMeta(const UiMeta& meta);`
    - `UiMeta sharedReadUiMeta();`
  - `telemetry_queue.h`:
    - `constexpr size_t kTelemetryQueueCapacity = 64;`
    - `struct TelemetrySample { uint32_t tMs; char mode; float tiltDeg; float gyroDeg; float filterDeg; float gx; int batteryLevel; uint32_t jitterMaxUs; int32_t encL; int32_t encR; int32_t motorL; int32_t motorR; };`
    - `struct TelemetryQueueStats { uint32_t droppedCount; uint16_t depth; };`
    - `void telemetryQueueInit();`
    - `void telemetryQueuePush(const TelemetrySample& sample);`
    - `bool telemetryQueuePop(TelemetrySample& out);`
    - `uint32_t telemetryQueueDrain();`
    - `TelemetryQueueStats telemetryQueueStats();`
  - `telemetry_packet.h`:
    - `constexpr size_t kTelemetryMaxBatchSamples = 5;`
    - `constexpr size_t kTelemetryMaxPacketBytes = 1024;`
    - `char telemetryModeCode(Mode mode);`
    - `size_t telemetryFormatBatch(char* out, size_t outSize, const char* deviceId, const char* bootId, uint32_t pktSeq, const TelemetrySample* samples, size_t sampleCount);`

- [ ] **Step 1: `shared_state.h` / `shared_state.cpp`에 `UiMeta` 스핀락 전달 추가**
  - `shared_state.h`에 `#include "mode.h"`와 `UiMeta`, `sharedPublishUiMeta`, `sharedReadUiMeta` 선언 추가.
  - `shared_state.cpp`의 정적 `UiMeta latestUiMeta`를 기존 `stateMux` 스핀락으로 보호한다. `sharedStateInit(CalSource cal)`에서 `latestUiMeta = {Mode::Charging, 0, 0}`으로 초기화한다(초기 안전 기본값 `Charging`, `lastJitterMaxUs = 0`).

- [ ] **Step 2: `telemetry_queue.h` / `telemetry_queue.cpp` 구현**
  - 고정 배열 `TelemetrySample buffer[kTelemetryQueueCapacity]`, `size_t head = 0`, `size_t tail = 0`, `size_t count = 0`, `uint32_t dropped = 0`, 독립 스핀락 `portMUX_TYPE queueMux = portMUX_INITIALIZER_UNLOCKED`.
  - `telemetryQueueInit()`: 임계구역에서 `head = tail = count = 0; dropped = 0;`.
  - `telemetryQueuePush(sample)`:
    - `count == kTelemetryQueueCapacity`이면 `tail = (tail + 1) % kTelemetryQueueCapacity; --count; ++dropped;`로 가장 오래된 슬롯을 버린 뒤 `buffer[head] = sample; head = (head + 1) % kTelemetryQueueCapacity; ++count;`.
  - `telemetryQueuePop(out)`: `count == 0`이면 `false`, 아니면 `out = buffer[tail]; tail = (tail + 1) % kTelemetryQueueCapacity; --count; return true;`.
  - `telemetryQueueDrain()`: 현재 쌓인 모든 항목을 비우고 비운 개수를 반환한다(`size_t drained = count; tail = head; count = 0;`). `dropped`는 건드리지 않는다(드레인 폐기는 호출자인 `netTask`가 별도 통계에 더한다).
  - `telemetryQueueStats()`: `{dropped, static_cast<uint16_t>(count)}`를 임계구역에서 복사 반환.

- [ ] **Step 3: `telemetry_packet.h` / `telemetry_packet.cpp` 구현**
  - `telemetryModeCode(Mode mode)`: `Normal` → `'N'`, `Charging` → `'C'`, `Wired` → `'W'`.
  - `telemetryFormatBatch(...)`:
    - `out == nullptr || outSize == 0 || samples == nullptr || sampleCount == 0 || sampleCount > kTelemetryMaxBatchSamples || deviceId == nullptr || bootId == nullptr`이면 `0` 반환.
    - 첫 줄: `snprintf`로 `#v1,%s,%s,%lu,-\n` (`(unsigned long)pktSeq`).
    - 각 샘플 줄: `tiltDeg`, `gyroDeg`, `filterDeg`, `gx`는 `isnan(v)` 또는 `!isfinite(v)`이면 `"nan"`, 아니면 `%.2f`로 로컬 16B 버퍼에 포맷.
    - 샘플 행 형식: `%lu,%c,%s,%s,%s,%s,%d,%lu,%ld,%ld,%ld,%ld\n` (순서: `tMs`, `mode`, `tilt`, `gyro`, `filt`, `gx`, `batteryLevel`, `jitterMaxUs`, `encL`, `encR`, `motorL`, `motorR`).
    - 매 `snprintf`마다 반환값 `n < 0 || (size_t)n >= remaining`이면 `out[0] = '\0'; return 0;`으로 버퍼 초과를 원천 차단. 최종 기록 길이가 `kTelemetryMaxPacketBytes` 초과여도 `0` 반환.
    - 성공 시 기록한 바이트 수(NUL 제외) 반환.

- [ ] **Step 4: 컴파일 확인**
  - Run: `pio run -d firmware/balance`
  - Expected: 종료 코드 `0`, 경고·오류 없이 빌드 성공.

- [ ] **Step 5: 커밋**
  - `git add firmware/balance/src/shared_state.h firmware/balance/src/shared_state.cpp firmware/balance/src/telemetry_queue.h firmware/balance/src/telemetry_queue.cpp firmware/balance/src/telemetry_packet.h firmware/balance/src/telemetry_packet.cpp`
  - `git commit -m "[SCRUM-357] Add telemetry ring buffer, v1 packet formatter, and UI metadata state"`

---

### 작업 2: Wi-Fi/UDP 전송 태스크, 버튼 C, 화면 상태 줄, 시크릿 폴백 연결 (`SCRUM-357` 후반)

**Files:**
- Modify: `.gitignore`
- Create: `firmware/balance/src/wifi_secrets.example.h`
- Create: `firmware/balance/src/net_task.h`
- Create: `firmware/balance/src/net_task.cpp`
- Modify: `firmware/balance/src/ui.h`
- Modify: `firmware/balance/src/ui.cpp`
- Modify: `firmware/balance/src/main.cpp`

**Interfaces:**
- Consumes: `telemetry_queue.h`, `telemetry_packet.h`, `shared_state.h` (작업 1 산출물)
- Produces:
  - `net_task.h`:
    - `enum class NetState { Disabled, Connecting, Connected, Backoff };`
    - `struct NetStatus { bool enabled; bool configured; NetState state; int rssi; uint32_t txPackets; uint32_t dropSamples; uint16_t queueDepth; };`
    - `const char* netStateName(NetState state);` (`"disabled"`, `"connecting"`, `"connected"`, `"backoff"`)
    - `void netInit();`
    - `void netSetEnabled(bool enabled);`
    - `bool netToggleEnabled();`
    - `NetStatus netGetStatus();`
    - `void netTask(void* param);`
  - `ui.h`:
    - `UiState`에 `bool netEnabled; NetState netState; int netRssi; uint32_t netTxPackets;` 필드 추가(`net_task.h`의 `NetState` 포함).

- [ ] **Step 1: `.gitignore`와 `wifi_secrets.example.h` 추가**
  - `.gitignore` 끝에 `firmware/balance/src/wifi_secrets.h` 추가.
  - `firmware/balance/src/wifi_secrets.example.h` 생성:
    ```cpp
    #pragma once
    // 이 파일을 wifi_secrets.h로 복사해 집 Wi-Fi와 수신기 IP를 채운다.
    // wifi_secrets.h는 .gitignore에 등록되어 커밋되지 않는다.
    #define WIFI_SSID ""
    #define WIFI_PASSWORD ""
    #define TELEMETRY_HOST ""
    #define TELEMETRY_PORT 5050
    #define TELEMETRY_DEVICE_ID "bala2-v1"
    ```

- [ ] **Step 2: `net_task.h` / `net_task.cpp` 구현**
  - 시크릿 포함 및 폴백:
    ```cpp
    #if __has_include("wifi_secrets.h")
    #include "wifi_secrets.h"
    #endif
    #ifndef WIFI_SSID
    #define WIFI_SSID ""
    #endif
    #ifndef WIFI_PASSWORD
    #define WIFI_PASSWORD ""
    #endif
    #ifndef TELEMETRY_HOST
    #define TELEMETRY_HOST ""
    #endif
    #ifndef TELEMETRY_PORT
    #define TELEMETRY_PORT 5050
    #endif
    #ifndef TELEMETRY_DEVICE_ID
    #define TELEMETRY_DEVICE_ID "bala2-v1"
    #endif
    ```
  - `netInit()`:
    - `esp_random()`으로 32비트 난수를 얻어 `bootId`를 소문자 8자리 16진수(`snprintf(bootId, sizeof(bootId), "%08lx", (unsigned long)esp_random())`)로 1회 생성.
    - `configured = (WIFI_SSID[0] != '\0') && (TELEMETRY_HOST[0] != '\0') && (TELEMETRY_PORT > 0) && (TELEMETRY_PORT <= 65535)`.
    - `enabled = configured` (설정이 비어 있으면 기본 OFF).
    - `targetIpParsed = targetIp.fromString(TELEMETRY_HOST)`로 LAN IP 사전 파싱(성공 시 `udp.beginPacket(targetIp, kPort)` 사용해 DNS 블로킹 원천 차단, 실패 시 호스트 문자열 폴백).
  - 상태 머신 (`netTask`, 10ms 루프 `vTaskDelay(pdMS_TO_TICKS(10))`, Core 0, 우선순위 `tskIDLE_PRIORITY + 1`, 스택 `6144`):
    - 공통 상수: `kConnectTimeoutMs = 8000`, `kBackoffInitialMs = 2000`, `kBackoffMaxMs = 15000`, `kBatchFlushMs = 120`.
    - `enabled == false` 또는 `!configured`:
      - 직전 상태가 `Disabled`가 아니었으면 `udp.stop(); WiFi.disconnect(true); WiFi.mode(WIFI_OFF);`.
      - 현재 배치 버퍼 비우고 `telemetryQueueDrain()`만 호출(OFF 상태에서는 드롭 카운트 증가 없이 비움). 상태 `Disabled`, `rssi = 0`.
    - `enabled == true && configured`:
      - `Disabled`에서 진입 또는 `Backoff` 만료 시: `WiFi.mode(WIFI_STA); WiFi.persistent(false); WiFi.setAutoReconnect(false); WiFi.setSleep(false); WiFi.begin(WIFI_SSID, WIFI_PASSWORD);` → 상태 `Connecting`, `connectStartMs = now`.
      - `Connecting`:
        - `WiFi.status() == WL_CONNECTED`이면 `udp.begin(0)` 호출 후 상태 `Connected`, `backoffMs = kBackoffInitialMs`, `batchCount = 0`.
        - `now - connectStartMs >= kConnectTimeoutMs`이면 `WiFi.disconnect(false);` 후 상태 `Backoff`, `backoffUntilMs = now + backoffMs`, `backoffMs = min(backoffMs * 2, kBackoffMaxMs)`.
        - 연결 중 동안 `netDropped += telemetryQueueDrain();`로 큐를 비워 백프레셔 누적 방지.
      - `Backoff`:
        - `netDropped += telemetryQueueDrain();`로 큐 비움.
        - `now >= backoffUntilMs`이면 다시 `Connecting` 진입.
      - `Connected`:
        - `WiFi.status() != WL_CONNECTED`이면 `udp.stop(); WiFi.disconnect(false);` 후 상태 `Backoff`, `backoffUntilMs = now + kBackoffInitialMs`, `backoffMs = kBackoffInitialMs * 2`, 미전송 배치 버퍼 수만큼 `netDropped += batchCount; batchCount = 0;`.
        - 연결 유지 중:
          - `telemetryQueuePop(sample)`로 샘플을 꺼내 `batch[batchCount++]`에 적재(첫 샘플 적재 시각 `batchFirstMs = now`).
          - `batchCount >= kTelemetryMaxBatchSamples` 또는 (`batchCount > 0 && now - batchFirstMs >= kBatchFlushMs`)이면:
            - `telemetryFormatBatch(pktBuf, sizeof(pktBuf), TELEMETRY_DEVICE_ID, bootId, pktSeq, batch, batchCount)` 호출.
            - 길이가 `> 0`이면 `udp.beginPacket(...)` → `udp.write(...)` → `udp.endPacket()` 전송.
            - 성공 시 `++pktSeq; ++txPackets;`, 실패 시 `netDropped += batchCount;`.
            - `batchCount = 0;` 초기화.
          - 500ms마다 `rssi = WiFi.RSSI()` 갱신.
    - 매 루프 끝(또는 상태 변경 시) 스핀락(`portMUX_TYPE netMux`)으로 `NetStatus` 스냅샷 갱신(`dropSamples = queueStats.droppedCount + netDropped`, `queueDepth = queueStats.depth`).
  - `netToggleEnabled()`: 스핀락으로 `desiredEnabled = !desiredEnabled` 전환 후 새 값 반환(`!configured`여도 토글 의사는 기록하되 `netTask`는 `!configured`면 항상 `Disabled` 유지하고 시리얼에 안내).

- [ ] **Step 3: `ui.h` / `ui.cpp`에 네트워크 상태 1줄 및 `C:net` 안내 추가**
  - `ui.h`에 `#include "net_task.h"` 추가하고 `UiState`에 `netEnabled`, `netState`, `netRssi`, `netTxPackets` 추가.
  - `ui.cpp`의 `drawSensorScreen`:
    - `y=186`(size 2, `GYR` y=160과 안내 y=210 사이):
      - `!s.netEnabled` 또는 `NetState::Disabled`: 회색(`TFT_DARKGREY`) `"NET OFF"`
      - `NetState::Connected`: 초록(`TFT_GREEN`) `"NET ON %ddBm #%lu"` (`s.netRssi`, `(unsigned long)s.netTxPackets`)
      - `NetState::Connecting`: 노랑(`TFT_YELLOW`) `"NET CONN..."`
      - `NetState::Backoff`: 주황(`TFT_ORANGE`) `"NET RETRY"`
    - `y=210` 안내 줄을 `"A:scr B:wire C:net"`으로 갱신(기존 `320px` 폭 안: 18자 × 12px = 216px, 여유 충분).
  - `drawChargingScreen`: 기존 USB 안전 충전 화면 구성은 그대로 유지한다.

- [ ] **Step 4: `main.cpp` 연결**
  - 상수 추가: `kTelemetryDivisor = 4` (200Hz / 4 = 50Hz), `kNetStackSize = 6144`, `kNetPriority = tskIDLE_PRIORITY + 1`, `kNetCore = 0`, `kNetPrintIntervalMs = 1000`.
  - `controlTask`:
    - 로컬 카운터 `uint32_t telemetryTicks = 0;` 추가.
    - `sharedPublishControl(snap);` 직후 `++telemetryTicks; if (telemetryTicks >= kTelemetryDivisor) { telemetryTicks = 0; ... }`:
      - `const UiMeta meta = sharedReadUiMeta();`
      - `TelemetrySample ts = {millis(), telemetryModeCode(meta.mode), tiltDeg, gyroDeg, filterDeg, s.gx, meta.batteryLevel, meta.lastJitterMaxUs, 0, 0, 0, 0};`
      - `telemetryQueuePush(ts);`
    - 참고: `s.gx`는 기존 `printStatus`의 `gx=%.2f`와 동일한 원시 IMU X축 각속도(deg/s)를 사용한다.
  - `uiTask`:
    - 로컬 변수 `uint32_t lastJitterMaxUs = 0;`, `uint32_t lastNetPrint = millis();` 추가.
    - 루프 시작 시 초기 `UiMeta` 1회 게시(`{decideMode(wiredOn, usbPower), batteryLevel, 0}`).
    - `M5.BtnC.wasPressed()` 처리: `const bool nextOn = netToggleEnabled(); Serial.printf("net: toggle %s\n", nextOn ? "on" : "off");`.
    - `mode` 결정·배터리 갱신·지터 요약 수신(`lastJitterMaxUs = js.maxUs;`) 시 `sharedPublishUiMeta({mode, batteryLevel, lastJitterMaxUs});` 갱신.
    - `uiDraw(state)` 호출 전 `const NetStatus ns = netGetStatus();`를 읽어 `state.netEnabled = ns.enabled; state.netState = ns.state; state.netRssi = ns.rssi; state.netTxPackets = ns.txPackets;` 채우기.
    - 1000ms마다 `net:` 시리얼 줄 출력:
      `Serial.printf("net: enabled=%d state=%s rssi=%d tx_pkt=%lu drop=%lu q=%u\n", ns.enabled ? 1 : 0, netStateName(ns.state), ns.rssi, (unsigned long)ns.txPackets, (unsigned long)ns.dropSamples, (unsigned)ns.queueDepth);`
  - `setup()`:
    - `sharedStateInit(calSource);` 직후 `sharedPublishUiMeta({initMode, initBatteryLevel, 0});`, `telemetryQueueInit();`, `netInit();` 호출.
    - `xTaskCreatePinnedToCore(netTask, "net", kNetStackSize, nullptr, kNetPriority, nullptr, kNetCore)` 생성(실패 시 `"net task create failed"` 출력).

- [ ] **Step 5: `wifi_secrets.h` 없는 상태에서 컴파일 확인**
  - Run: `pio run -d firmware/balance`
  - Expected: 종료 코드 `0`, `wifi_secrets.h` 없이도 경고·오류 없이 성공.

- [ ] **Step 6: `git status`로 시크릿 파일 미포함 확인 후 커밋**
  - Run: `git status --short` (반드시 `wifi_secrets.h`가 untracked/staged에 없어야 함)
  - `git add .gitignore firmware/balance/src/wifi_secrets.example.h firmware/balance/src/net_task.h firmware/balance/src/net_task.cpp firmware/balance/src/ui.h firmware/balance/src/ui.cpp firmware/balance/src/main.cpp`
  - `git commit -m "[SCRUM-357] Add Core 0 Wi-Fi UDP telemetry task, BtnC toggle, and UI net line"`

---

### 작업 3: 실기 E2E 검증 및 4조건 제어 주기 지터 실측 (`SCRUM-360` — 노트북 실기 절차)

> **참고:** 이 작업은 코드 작성(DeepSeek)이 아니라 `SCRUM-357`·`SCRUM-358`·`SCRUM-359` 머지 후 노트북에서 `COM4` 실기와 로컬 수신기(`agent-job-scheduler`)를 연결해 수행하는 실험·집필 작업이다.

**Files:**
- Create: `docs/journal/data/2026-12-01-wifi-jitter-off.log`
- Create: `docs/journal/data/2026-12-01-wifi-jitter-reconnect.log`
- Create: `docs/journal/data/2026-12-01-wifi-jitter-udp-ok.log`
- Create: `docs/journal/data/2026-12-01-wifi-jitter-receiver-down.log`
- Create: `docs/journal/2026-12-01-wifi-udp-streaming-and-jitter.md`

- [ ] **Step 1: 로컬 PC에 `wifi_secrets.h` 작성 및 실기 굽기**
  - `firmware/balance/src/wifi_secrets.example.h`를 `wifi_secrets.h`(git 제외)로 복사해 집 Wi-Fi SSID/비밀번호와 로컬 PC LAN IP, 포트 `5050` 입력.
  - `python tools.py flash balance --port COM4`로 업로드(굽기 담당 `flash_lite` 서브에이전트).

- [ ] **Step 2: 로컬 수신기·대시보드 E2E 확인**
  - `agent-job-scheduler`에서 `python robot_receiver.py --host 0.0.0.0 --port 5050`와 `python run_dashboard.py` 실행.
  - `http://127.0.0.1:8780/robot`에서 실시간 50Hz 그래프(`tilt`/`gyro`/`filt`, `jitter_max_us`/`gx`), 세션 전환, CSV 내보내기 동작 확인.

- [ ] **Step 3: 4가지 네트워크 조건별 60초 시리얼 로그 수집 (`COM4`, `BtnB` 유선 모드)**
  - 조건 1 (**Wi-Fi OFF**): `BtnC`로 스트리밍 OFF → `net: enabled=0 state=disabled` 확인, 60초 로그 저장 → 기준선 `min/avg/max/over` 집계.
  - 조건 2 (**재연결 시도/백오프**): 잘못된 SSID 또는 공유기 차단 상태에서 `BtnC` ON → `connecting`/`backoff` 반복 중 60초 로그 저장 → 최대 지터 피크 및 `drop` 확인.
  - 조건 3 (**정상 UDP 50Hz**): 정상 SSID + 수신기 ON → `state=connected`, `tx_pkt` 초당 ~10 증가 확인, 60초 로그 저장 → 지터 및 서버 `packets_lost` 집계.
  - 조건 4 (**수신기 OFF**): 수신기 프로세스 중지 상태에서 60초 로그 저장 → Core 1 지터 무영향 및 정상 동작 확인.

- [ ] **Step 4: 집필 노트 작성 및 커밋**
  - `docs/journal/2026-12-01-wifi-udp-streaming-and-jitter.md`에 4조건 비교표(근거 표기: `실측`)와 Core 0/1 격리 관찰 내용 기록 후 커밋.
