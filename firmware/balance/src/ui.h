#pragma once
#include "imu_reader.h"
#include "mode.h"

struct UiState {
  Mode mode;
  ImuSample imu;
  float tiltDeg;     // NAN 가능
  int batteryLevel;  // 0~100
  bool charging;
  bool motorOk;
};

// 캔버스(8비트 색, 화면 크기)를 setup에서 한 번 만든다. 실패하면 시리얼에 "canvas alloc failed".
void uiBegin();

// 화면을 끄거나 켠다. 켤 때 밝기 40.
void uiSetScreenOn(bool on);

// 화면이 꺼져 있으면 아무것도 하지 않는다. Charging이면 충전 화면, 아니면 센서 화면.
void uiDraw(const UiState& s);
