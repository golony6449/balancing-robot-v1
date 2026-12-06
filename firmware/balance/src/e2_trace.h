#pragma once
#include <stdint.h>

// SCRUM-360 후속 E2 실험용 계측(머지하지 않는 실험 브랜치 experiment/e2-jitter-trace).
// 제어 태스크(Core 1)가 틱을 늦게 깬 순간, 화면 태스크(Core 0)가 무엇을 하던 중이었는지 기록한다.
// Core 0은 단계 시작·끝 시각(32비트, 정렬된 쓰기라 원자적)을 남기기만 하고,
// Core 1은 늦은 틱에서 그 시각을 읽어 분류한 뒤 스핀락으로 짧게 기록한다.

// Core 0(uiTask): 화면 그리기와 배터리 I2C 구간 표시
void e2MarkDrawStart();
void e2MarkPushStart();
void e2MarkPushEnd();
void e2MarkBattStart();
void e2MarkBattEnd();

// Core 0(netTask): E2b — UDP 송신, RSSI 읽기, 10ms 루프 깨어남
void e2MarkNetWake();
void e2MarkTxStart();
void e2MarkTxEnd();
void e2MarkRssiStart();
void e2MarkRssiEnd();

// Core 1(controlTask): 매 틱 호출. expectedUs는 원래 깨어났어야 할 시각.
void e2OnControlTick(uint32_t expectedUs, uint32_t nowUs);
// Core 1: IMU 읽기 전 I2C 뮤텍스를 잡는 데 걸린 시간, 한 틱의 처리 시간
void e2RecordI2cWait(uint32_t waitUs);
void e2RecordBusy(uint32_t busyUs);

// Core 0: 1초마다 요약 줄(e2:)과 늦은 틱 줄(e2late:)을 시리얼로 낸다.
void e2PrintSecond();
