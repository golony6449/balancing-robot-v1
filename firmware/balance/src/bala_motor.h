#pragma once
#include <stdint.h>

// Bala2 모터 보드(I2C 0x3A, 보드 안 STM32F030이 PWM·엔코더를 맡는다).
// 모든 함수는 내부 I2C(M5.In_I2C)를 쓰므로 호출하는 쪽이 I2cGuard를 잡고 부른다.
namespace bala {

constexpr uint8_t kMotorAddr = 0x3A;
constexpr uint8_t kRegSpeed = 0x00;    // 속도 int16 big-endian x2 (왼쪽, 오른쪽)
constexpr uint8_t kRegEncoder = 0x10;  // 엔코더 int32 big-endian x2
constexpr uint32_t kI2cFreq = 400000;

// 방향(SCRUM-361 실측, 2026-12-06):
//  - 양쪽에 같은 +값을 주면 두 바퀴가 같은 쪽으로 돈다(보드가 마주 보는 모터를 맞춰 준다).
//    그 방향은 로봇의 "뒤"(화면 반대쪽)다. +150에서 엔코더가 초당 약 -350카운트.
//  - 엔코더는 앞(화면 쪽)으로 굴리면 +, 뒤로 굴리면 -. 양쪽 부호가 같다.
//  - 바퀴 한 바퀴는 약 370~390카운트(손으로 한 바퀴 굴려 잰 값, 추정).
//  → 명령 부호와 엔코더 부호가 반대다. "앞 = +"로 맞추는 것은 각도 PID(SCRUM-364)에서 정한다.
// 보드가 받는 속도 범위는 -1023~1023(UiFlow bala2 문서 기준, 문헌 기반).
constexpr int16_t kMotorFullScale = 1023;
// 펌웨어가 실제로 내보내는 상한(SCRUM-361: 처음엔 낮게). 약 20%. 튜닝이 진행되면 올린다.
constexpr int16_t kMotorLimit = 200;

// v를 [-limit, limit]로 자른다. limit은 0~kMotorFullScale로 먼저 묶는다(하드웨어 없는 순수 함수).
inline int16_t clampMotor(int32_t v, int32_t limit) {
  if (limit < 0) limit = 0;
  if (limit > kMotorFullScale) limit = kMotorFullScale;
  if (v > limit) return (int16_t)limit;
  if (v < -limit) return (int16_t)(-limit);
  return (int16_t)v;
}

// 속도 명령을 쓴다. 값은 kMotorLimit으로 잘라서 보낸다. 실제로 보낸 값을 out에 돌려준다.
bool setMotorSpeed(int32_t left, int32_t right, int16_t* outLeft = nullptr,
                   int16_t* outRight = nullptr);

// 모터 속도를 0으로 쓴다. 성공 여부를 돌려준다.
bool stopMotors();

// 엔코더 값을 읽는다. 실패하면 false.
bool readEncoders(int32_t& left, int32_t& right);

}  // namespace bala
