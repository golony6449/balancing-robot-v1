#pragma once
#include <stddef.h>
#include <stdint.h>

#include "mode.h"
#include "telemetry_queue.h"

// 프로토콜 v1: 헤더 1줄 + 샘플 1~5줄, UTF-8 텍스트, 줄바꿈 \n.
constexpr size_t kTelemetryMaxBatchSamples = 5;
constexpr size_t kTelemetryMaxPacketBytes = 1024;

// Mode를 프로토콜의 한 글자 코드로 바꾼다. Normal='N', Charging='C', Wired='W'.
char telemetryModeCode(Mode mode);

// 샘플 배치를 UDP로 보낼 텍스트 한 덩어리로 조립한다. 하드웨어에 기대지 않는 순수 함수.
// 성공하면 기록한 바이트 수(NUL 제외), 실패(인자 오류·버퍼 부족·1024B 초과)하면 0.
// out은 항상 NUL로 끝나며 outSize를 넘겨 쓰지 않는다.
size_t telemetryFormatBatch(char* out, size_t outSize, const char* deviceId, const char* bootId,
                            uint32_t pktSeq, const TelemetrySample* samples, size_t sampleCount,
                            const char* hmacKey = nullptr);
