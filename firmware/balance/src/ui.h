#pragma once
#include "gyro_cal.h"
#include "imu_reader.h"
#include "mode.h"
#include "motor_safety.h"
#include "net_task.h"

struct UiState {
  Mode mode;
  ImuSample imu;
  float tiltDeg;     // NAN 가능
  int batteryLevel;  // 0~100
  UsbPowerState usbPower;
  bool motorOk;
  int16_t motorL;  // 보낸 속도 명령(SCRUM-361)
  int16_t motorR;
  int32_t encL;    // 엔코더 누적값
  int32_t encR;
  CalSource cal;  // 자이로 보정 출처
  // 네트워크 상태(SCRUM-357): 화면 한 줄 표시용
  bool netEnabled;
  NetState netState;
  int netRssi;
  uint32_t netTxPackets;
  // 모터 안전(SCRUM-362): 게이트가 막은 이유와 제어 루프 감시 결과
  SafetyReason safetyReason;
  bool controlStalled;
};

// 캔버스(8비트 색, 화면 크기)를 setup에서 한 번 만든다. 실패하면 시리얼에 "canvas alloc failed".
void uiBegin();

// 화면을 끄거나 켠다. 켤 때 밝기 40.
void uiSetScreenOn(bool on);

// 화면이 꺼져 있으면 아무것도 하지 않는다. Charging이면 충전 화면, 아니면 센서 화면.
void uiDraw(const UiState& s);

// 자이로 보정 카운트다운 화면. 부팅 직후 보정이라 화면이 꺼져 있어도 그린다.
void uiDrawCalibration(int secondsLeft);
