#pragma once

#include "pid_params.h"

// NVS(아두이노 Preferences)에 PID 계수를 저장하고 읽는다. 이름공간은 "balpid".
// ver=2는 6개(kp·ki·kd·target_deg·vkp·vki), 구 펌웨어의 ver=1은 4개를 읽고
// vkp·vki를 0으로 채운다(SCRUM-367 하위 호환).
// 저장값이 없거나 버전·크기·범위 검증에 실패하면 false를 돌려준다.
bool loadPidParams(PidParams& out);

// 유효한 PID 계수 6개를 NVS에 ver=2로 저장한다. 성공 여부를 돌려준다.
bool savePidParams(const PidParams& p);
