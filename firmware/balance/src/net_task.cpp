// Core 0에서 도는 Wi-Fi UDP 텔레메트리 전송 태스크.
// 제어 태스크(Core 1)는 이 파일의 상태를 모르고, 링 버퍼에 샘플만 넣는다.
// Wi-Fi가 끊겨도 netTask가 큐를 비우며 백오프로 재시도하므로 Core 1은 막히지 않는다.
#include "net_task.h"

#include <Arduino.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <esp_random.h>
#include <freertos/FreeRTOS.h>
#include <freertos/portmacro.h>
#include <freertos/task.h>
#include <stdio.h>

#include "pid_protocol.h"
#include "pid_service.h"
#include "shared_state.h"
#include "telemetry_packet.h"
#include "telemetry_queue.h"

// 시크릿은 wifi_secrets.h(깃 제외)에서 읽고, 파일이 없으면 빈 값으로 컴파일한다.
// SSID 또는 TELEMETRY_HOST가 비어 있으면 스트리밍은 Disabled로 시작한다.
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
#ifndef TELEMETRY_HMAC_KEY
#define TELEMETRY_HMAC_KEY ""
#endif

namespace {

constexpr uint32_t kTaskLoopMs = 10;
constexpr uint32_t kConnectTimeoutMs = 8000;
constexpr uint32_t kBackoffInitialMs = 2000;
constexpr uint32_t kBackoffMaxMs = 15000;
constexpr uint32_t kBatchFlushMs = 120;
constexpr uint32_t kRssiIntervalMs = 500;
constexpr size_t kMaxRxPacketsPerTick = 4;

// uiTask(의사 설정·상태 스냅샷)와 netTask가 함께 쓰는 값을 보호하는 짧은 임계구역용 스핀락.
portMUX_TYPE netMux = portMUX_INITIALIZER_UNLOCKED;

bool desiredEnabled = false;  // 스트리밍을 켜려는 의사
bool configured = false;      // 시크릿·포트가 채워졌는지
char bootId[9] = {0};         // 소문자 8자리 16진수
IPAddress targetIp;
bool targetIpParsed = false;

// 아래 상태는 netTask만 만진다.
NetState taskState = NetState::Disabled;
uint32_t backoffMs = kBackoffInitialMs;
uint32_t backoffUntilMs = 0;
uint32_t connectStartMs = 0;
uint32_t pktSeq = 0;
uint32_t txPackets = 0;
uint32_t droppedByNet = 0;
uint32_t rxCmds = 0;
uint32_t rxCmdInvalid = 0;
int rssi = 0;
TelemetrySample batch[kTelemetryMaxBatchSamples];
size_t batchCount = 0;
uint32_t batchFirstMs = 0;
uint32_t lastRssiMs = 0;
PidCmdTracker cmdTracker = {};

// uiTask가 읽는 스냅샷. 변경 시 netMux로 보호한다.
NetStatus statusSnapshot = {false, false, NetState::Disabled, 0, 0, 0, 0, 0, 0};

bool readDesiredEnabled() {
  portENTER_CRITICAL(&netMux);
  const bool value = desiredEnabled;
  portEXIT_CRITICAL(&netMux);
  return value;
}

// 상태 머신 한 바퀴가 끝날 때마다 현재 통계를 스냅샷으로 복사한다.
void publishStatus() {
  const TelemetryQueueStats q = telemetryQueueStats();
  const NetStatus snapshot = {
      readDesiredEnabled(), configured, taskState, rssi, txPackets, q.droppedCount + droppedByNet,
      q.depth,              rxCmds,     rxCmdInvalid,
  };
  portENTER_CRITICAL(&netMux);
  statusSnapshot = snapshot;
  portEXIT_CRITICAL(&netMux);
}

// Wi-Fi를 STA 모드로 켜고 연결을 시작한다.
void startConnect(uint32_t now) {
  WiFi.mode(WIFI_STA);
  WiFi.persistent(false);       // 매 부팅 플래시 쓰기 방지
  WiFi.setAutoReconnect(false); // 드라이버 내부 재연결을 끄고 netTask가 직접 백오프한다
  WiFi.setSleep(false);         // 모뎀 슬립에 의한 패킷 지연 방지
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  taskState = NetState::Connecting;
  connectStartMs = now;
  rssi = 0;  // 연결 전 RSSI는 의미가 없다
}

// UDP 한 패킷을 보낸다. 목적지 IP를 미리 파싱했으면 DNS 블로킹 없이 그 IP로 보낸다.
bool sendPacket(WiFiUDP& udp, const char* data, size_t len) {
  const bool begun =
      targetIpParsed ? (udp.beginPacket(targetIp, static_cast<uint16_t>(TELEMETRY_PORT)) == 1)
                     : (udp.beginPacket(TELEMETRY_HOST, static_cast<uint16_t>(TELEMETRY_PORT)) == 1);
  if (!begun) {
    return false;
  }
  const size_t written = udp.write(reinterpret_cast<const uint8_t*>(data), len);
  const bool ended = udp.endPacket() == 1;
  return written == len && ended;
}

bool sendPacketTo(WiFiUDP& udp, const IPAddress& ip, uint16_t port, const char* data, size_t len) {
  if (udp.beginPacket(ip, port) != 1) {
    return false;
  }
  const size_t written = udp.write(reinterpret_cast<const uint8_t*>(data), len);
  const bool ended = udp.endPacket() == 1;
  return written == len && ended;
}

// UDP 소켓에서 들어온 #cmd1 명령을 틱당 최대 kMaxRxPacketsPerTick개 논블로킹으로 처리한다.
void handleIncomingCommands(WiFiUDP& udp) {
  for (size_t i = 0; i < kMaxRxPacketsPerTick; ++i) {
    const int pktSize = udp.parsePacket();
    if (pktSize <= 0) break;

    const IPAddress remoteIp = udp.remoteIP();
    const uint16_t remotePort = udp.remotePort();

    if (pktSize > static_cast<int>(kPidMaxPacketBytes)) {
      while (udp.read() >= 0) {
      }
      ++rxCmdInvalid;
      continue;
    }

    char rxBuf[kPidMaxPacketBytes + 1];
    const int readLen = udp.read(reinterpret_cast<uint8_t*>(rxBuf), static_cast<size_t>(pktSize));
    if (readLen <= 0) {
      ++rxCmdInvalid;
      continue;
    }
    rxBuf[readLen] = '\0';

    PidCommand cmd = {};
    const PidCmdParseResult parseRes =
        pidParseVerifiedCommand(rxBuf, static_cast<size_t>(readLen), TELEMETRY_DEVICE_ID, bootId,
                                TELEMETRY_HMAC_KEY, cmd);

    if (parseRes == PidCmdParseResult::Ignored || parseRes == PidCmdParseResult::BadAuth ||
        parseRes == PidCmdParseResult::BadSession || parseRes == PidCmdParseResult::Replay ||
        parseRes == PidCmdParseResult::InvalidFormat) {
      ++rxCmdInvalid;
      continue;
    }

    // 서명·세션·cmd_seq > 0 통과: 정상 명령과 인자/op 오류 모두 단조 순번·멱등 추적기에 통과시킨다.
    // UnknownOp는 정상 페이로드(제어문자 불가)와 겹치지 않는 센티넬로 멱등 키를 분리한다.
    const char* trackerPayload =
        (parseRes == PidCmdParseResult::UnknownOp) ? "\x01unknown" : cmd.rawPayload;
    const PidCmdDisposition disp =
        pidCmdTrackerCheck(cmdTracker, cmd.cmdSeq, cmd.op, trackerPayload);
    if (disp == PidCmdDisposition::Drop) {
      ++rxCmdInvalid;
      continue;
    }

    bool ackOk = false;
    PidError ackErr = PidError::None;
    PidParams ackParams = {};

    if (disp == PidCmdDisposition::Execute) {
      if (parseRes == PidCmdParseResult::Ok) {
        const PidExecResult execRes = pidServiceExecute(cmd.op, cmd.patch);
        ackOk = execRes.ok;
        ackErr = execRes.err;
        ackParams = execRes.params;
      } else {
        ackOk = false;
        if (parseRes == PidCmdParseResult::UnknownOp) {
          ackErr = PidError::UnknownOp;
        } else if (parseRes == PidCmdParseResult::OutOfRange) {
          ackErr = PidError::OutOfRange;
        } else {
          ackErr = PidError::InvalidParam;
        }
        ackParams = sharedReadPidParams();
      }
      pidCmdTrackerRecord(cmdTracker, cmd.cmdSeq, cmd.op, trackerPayload, ackOk, ackErr);
      ++rxCmds;
    } else {
      // 멱등 재전송: 부작용 없이 직전 결과와 현재 파라미터로 #ack1만 새로 서명해 재송신한다.
      ackOk = cmdTracker.lastOk;
      ackErr = cmdTracker.lastErr;
      ackParams = sharedReadPidParams();
    }

    char ackBuf[kPidMaxPacketBytes];
    const size_t ackLen =
        pidFormatAck(ackBuf, sizeof(ackBuf), TELEMETRY_DEVICE_ID, bootId, cmd.cmdSeq, ackOk,
                     ackErr, millis(), ackParams, TELEMETRY_HMAC_KEY);
    if (ackLen > 0) {
      sendPacketTo(udp, remoteIp, remotePort, ackBuf, ackLen);
    }
  }
}

}  // namespace

const char* netStateName(NetState state) {
  switch (state) {
    case NetState::Disabled: return "disabled";
    case NetState::Connecting: return "connecting";
    case NetState::Connected: return "connected";
    case NetState::Backoff: return "backoff";
  }
  return "disabled";
}

void netInit() {
  snprintf(bootId, sizeof(bootId), "%08lx", (unsigned long)esp_random());
  pidCmdTrackerInit(cmdTracker);
  rxCmds = 0;
  rxCmdInvalid = 0;

  configured = (WIFI_SSID[0] != '\0') && (TELEMETRY_HOST[0] != '\0') && (TELEMETRY_PORT > 0) &&
               (TELEMETRY_PORT <= 65535);
  targetIpParsed = configured && targetIp.fromString(TELEMETRY_HOST);

  portENTER_CRITICAL(&netMux);
  desiredEnabled = configured;  // 설정이 채워졌을 때만 부팅 시 ON
  statusSnapshot = {configured, configured, NetState::Disabled, 0, 0, 0, 0, 0, 0};
  portEXIT_CRITICAL(&netMux);
}

void netSetEnabled(bool enabled) {
  portENTER_CRITICAL(&netMux);
  desiredEnabled = enabled;
  portEXIT_CRITICAL(&netMux);
}

bool netToggleEnabled() {
  portENTER_CRITICAL(&netMux);
  desiredEnabled = !desiredEnabled;
  const bool value = desiredEnabled;
  portEXIT_CRITICAL(&netMux);
  return value;
}

NetStatus netGetStatus() {
  portENTER_CRITICAL(&netMux);
  const NetStatus copy = statusSnapshot;
  portEXIT_CRITICAL(&netMux);
  return copy;
}

void netTask(void*) {
  WiFiUDP udp;
  TickType_t lastWake = xTaskGetTickCount();

  for (;;) {
    vTaskDelayUntil(&lastWake, pdMS_TO_TICKS(kTaskLoopMs));
    const uint32_t now = millis();

    // 스트리밍 OFF 또는 설정 없음: RF를 완전히 끄고 큐만 비운다(drop 통계는 올리지 않음).
    if (!configured || !readDesiredEnabled()) {
      if (taskState != NetState::Disabled) {
        udp.stop();
        WiFi.disconnect(true);
        WiFi.mode(WIFI_OFF);
        taskState = NetState::Disabled;
        rssi = 0;
      }
      batchCount = 0;
      telemetryQueueDrain();
      publishStatus();
      continue;
    }

    switch (taskState) {
      case NetState::Disabled:
        // 토글로 막 켜졌거나, 재시도 대기 없이 처음 시작하는 경우.
        startConnect(now);
        break;

      case NetState::Connecting:
        if (WiFi.status() == WL_CONNECTED) {
          udp.begin(0);
          taskState = NetState::Connected;
          backoffMs = kBackoffInitialMs;
          batchCount = 0;
          lastRssiMs = now - kRssiIntervalMs;  // 다음 루프에서 바로 RSSI를 읽는다
        } else {
          // 연결되지 않은 동안 쌓인 샘플은 버려 제어 태스크의 백프레셔를 막는다.
          droppedByNet += telemetryQueueDrain();
          if (static_cast<uint32_t>(now - connectStartMs) >= kConnectTimeoutMs) {
            WiFi.disconnect(false);
            taskState = NetState::Backoff;
            backoffUntilMs = now + backoffMs;
            backoffMs = (backoffMs * 2 > kBackoffMaxMs) ? kBackoffMaxMs : backoffMs * 2;
          }
        }
        break;

      case NetState::Backoff:
        droppedByNet += telemetryQueueDrain();
        if (static_cast<int32_t>(now - backoffUntilMs) >= 0) {
          startConnect(now);
        }
        break;

      case NetState::Connected:
        if (WiFi.status() != WL_CONNECTED) {
          udp.stop();
          WiFi.disconnect(false);
          taskState = NetState::Backoff;
          backoffUntilMs = now + kBackoffInitialMs;
          backoffMs = kBackoffInitialMs * 2;
          rssi = 0;
          droppedByNet += static_cast<uint32_t>(batchCount);
          batchCount = 0;
        } else {
          TelemetrySample sample;
          while (batchCount < kTelemetryMaxBatchSamples && telemetryQueuePop(sample)) {
            if (batchCount == 0) {
              batchFirstMs = now;
            }
            batch[batchCount++] = sample;
          }

          // 5개가 모이거나(보통 100ms) 120ms가 지나면 한 패킷으로 보낸다.
          const bool full = batchCount >= kTelemetryMaxBatchSamples;
          const bool flushByTime =
              batchCount > 0 && static_cast<uint32_t>(now - batchFirstMs) >= kBatchFlushMs;
          if (full || flushByTime) {
            char pktBuf[kTelemetryMaxPacketBytes];
            const size_t len = telemetryFormatBatch(pktBuf, sizeof(pktBuf), TELEMETRY_DEVICE_ID,
                                                    bootId, pktSeq, batch, batchCount,
                                                    TELEMETRY_HMAC_KEY);
            const bool sent = len > 0 && sendPacket(udp, pktBuf, len);
            if (sent) {
              ++pktSeq;
              ++txPackets;
            } else {
              droppedByNet += static_cast<uint32_t>(batchCount);
            }
            batchCount = 0;
          }

          handleIncomingCommands(udp);

          if (static_cast<uint32_t>(now - lastRssiMs) >= kRssiIntervalMs) {
            lastRssiMs = now;
            rssi = WiFi.RSSI();
          }
        }
        break;
    }

    publishStatus();
  }
}
