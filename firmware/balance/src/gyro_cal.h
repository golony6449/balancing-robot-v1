#pragma once

// 자이로 오프셋 보정: 순수 계산. 하드웨어에 기대지 않는다.
struct GyroOffset {
  float x, y, z;  // deg/s
};

struct GyroStats {
  int count;                       // 샘플 수
  float meanX, meanY, meanZ;       // 평균 = 오프셋 후보
  float stdX, stdY, stdZ;          // 표준편차(흔들림)
  float maxDevX, maxDevY, maxDevZ; // 평균에서 가장 멀리 떨어진 샘플까지의 거리(절댓값)
};

enum class CalSource { Measured, Stored, None };

// "가만히 있었다"고 볼 기준(추정, 2026-11-29 실측 기록 기반)
constexpr float kStillStdMax = 1.0f;     // 표준편차 상한(deg/s), gx·gz
constexpr float kStillMaxDevMax = 3.0f;  // 최대 편차 상한(deg/s), gx·gz
// gy는 잡음이 커서(가만히 std 0.68~0.81, maxdev 2.4~2.7, 2026-11-29 실측) 가만히 둬도 가끔
// 기준을 넘었다. 약 2배 여유를 둔다. 책상 흔들림(std 3.6, maxdev 45 이상)은 여전히 걸러진다.
constexpr float kStillStdMaxY = 1.5f;
constexpr float kStillMaxDevMaxY = 5.0f;
constexpr float kOffsetAbsMax = 5.0f;    // 오프셋 크기 상한(deg/s), 넘으면 센서 이상
constexpr int kCalMinSamples = 200;      // 이보다 적게 모이면 판정하지 않는다

// 사용자가 SCRUM-350에서 작성한다
GyroStats computeGyroStats(const float* gx, const float* gy, const float* gz, int count);
bool isStill(const GyroStats& s);
// 가만히 있지 않았다고 본 첫 번째 이유(예: "gy_std"). 통과하면 "ok". 시리얼 진단용.
const char* stillFailReason(const GyroStats& s);

const char* calSourceName(CalSource s);  // "measured" | "stored" | "none"
