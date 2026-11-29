#pragma once

#include "gyro_cal.h"

// NVS(아두이노 Preferences)에 자이로 오프셋을 저장하고 읽는다. 이름공간은 "balgyro".
// 저장값이 없거나 형식이 다르면 false.
bool loadGyroOffset(GyroOffset& out);

// 저장 성공 여부를 돌려준다.
bool saveGyroOffset(const GyroOffset& o);
