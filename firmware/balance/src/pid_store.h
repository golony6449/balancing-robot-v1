#pragma once

#include "pid_params.h"

// NVS(아두이노 Preferences)에 PID 계수를 저장하고 읽는다. 이름공간은 "balpid".
// 저장값이 없거나 버전·크기·범위 검증에 실패하면 false를 돌려준다.
bool loadPidParams(PidParams& out);

// 유효한 PID 계수 4개를 NVS에 저장한다. 성공 여부를 돌려준다.
bool savePidParams(const PidParams& p);
