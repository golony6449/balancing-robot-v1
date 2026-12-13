#pragma once
#include <stddef.h>
#include <stdint.h>

// 50Hz 텔레메트리 샘플을 제어 태스크(Core 1)와 네트워크 태스크(Core 0) 사이에서
// 논블로킹으로 넘기는 고정 크기 링 버퍼. 동적 할당을 쓰지 않는다.
constexpr size_t kTelemetryQueueCapacity = 64;  // 50Hz 기준 약 1.28초치

struct TelemetrySample {
  uint32_t tMs;       // 로봇 부팅 후 millis()
  char mode;          // 'N' | 'C' | 'W'
  float tiltDeg;      // 가속도 각도, NAN 가능
  float gyroDeg;      // 자이로 적분 각도, NAN 가능
  float filterDeg;    // 상보 필터 각도, NAN 가능
  float gx;           // X축 각속도(deg/s)
  int batteryLevel;   // 0~100
  uint32_t jitterMaxUs;  // 직전 1초 지터 윈도우 최대 주기(us)
  int32_t encL;          // 5~6단계 예약(현재 0)
  int32_t encR;
  int32_t motorL;
  int32_t motorR;
  float drvV;           // 조종 목표 앞뒤 속도(rev/s, 앞 = +). drive_cmd 출력(SCRUM-438)
  float drvW;           // 조종 목표 회전 속도(deg/s, 왼쪽 = +)
};

struct TelemetryQueueStats {
  uint32_t droppedCount;  // 큐가 가득 차서 버린(덮어쓴) 샘플 수
  uint16_t depth;         // 현재 쌓인 샘플 수
};

void telemetryQueueInit();
void telemetryQueuePush(const TelemetrySample& sample);
bool telemetryQueuePop(TelemetrySample& out);
uint32_t telemetryQueueDrain();
TelemetryQueueStats telemetryQueueStats();
