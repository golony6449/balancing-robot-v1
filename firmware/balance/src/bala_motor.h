#pragma once
#include <stdint.h>

// Bala2 모터 보드(I2C 0x3A). 이 회차에는 정지와 엔코더 읽기만 있다.
namespace bala {

constexpr uint8_t kMotorAddr = 0x3A;
constexpr uint8_t kRegSpeed = 0x00;    // 속도 int16 big-endian x2 (왼쪽, 오른쪽)
constexpr uint8_t kRegEncoder = 0x10;  // 엔코더 int32 big-endian x2
constexpr uint32_t kI2cFreq = 400000;

// 모터 속도를 0으로 쓴다. 성공 여부를 돌려준다.
bool stopMotors();

// 엔코더 값을 읽는다. 실패하면 false.
bool readEncoders(int32_t& left, int32_t& right);

}  // namespace bala
