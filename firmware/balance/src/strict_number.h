#pragma once
#include <stddef.h>
#include <stdint.h>

// UDP 명령(#cmd1, #drv1)이 함께 쓰는 엄격한 숫자 파서. 하드웨어·동적 할당에 기대지 않는 순수 C++.
// 입력은 NUL로 끝나지 않아도 되는 (포인터, 길이) 조각이다.

// 10진 숫자만으로 된 uint32(1~10자리, 0xFFFFFFFF 이하)를 읽는다. 부호·공백·꼬리 문자는 거부한다.
bool parseUint32Strict(const char* ptr, size_t len, uint32_t& out);

// 유한 10진 실수만 엄격히 허용한다(선행·후행 공백, 16진수 0x, nan/inf, 꼬리 문자 거부).
// -0은 +0으로 바꿔 돌려준다.
bool parseFiniteDecimalFloat(const char* ptr, size_t len, float& out);
