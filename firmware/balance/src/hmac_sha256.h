#pragma once
#include <stddef.h>
#include <stdint.h>

// 하드웨어·동적 할당에 기대지 않는 순수 C++ SHA-256 / HMAC-SHA256 모듈(SCRUM-394).
constexpr size_t kSha256BlockBytes = 64;
constexpr size_t kSha256DigestBytes = 32;
constexpr size_t kSha256HexChars = 64;

struct Sha256Ctx {
  uint32_t state[8];
  uint64_t totalBits;
  uint8_t buf[kSha256BlockBytes];
  size_t bufLen;
};

void sha256Init(Sha256Ctx& ctx);
void sha256Update(Sha256Ctx& ctx, const uint8_t* data, size_t len);
void sha256Final(Sha256Ctx& ctx, uint8_t out[kSha256DigestBytes]);

struct HmacSha256Ctx {
  Sha256Ctx inner;
  Sha256Ctx outer;
};

void hmacSha256Init(HmacSha256Ctx& ctx, const uint8_t* key, size_t keyLen);
void hmacSha256Update(HmacSha256Ctx& ctx, const uint8_t* data, size_t len);
void hmacSha256Final(HmacSha256Ctx& ctx, uint8_t out[kSha256DigestBytes]);

void hmacSha256(const uint8_t* key, size_t keyLen, const uint8_t* msg, size_t msgLen,
                uint8_t out[kSha256DigestBytes]);

// 바이트열을 소문자 16진수 문자열로 변환해 기록한다(outHex 크기는 최소 len * 2 + 1).
void bytesToLowerHex(const uint8_t* bytes, size_t len, char* outHex);

// 길이가 같은 두 바이트열을 타이밍 누출 없이 상수 시간에 비교한다.
bool constantTimeEqual(const uint8_t* a, const uint8_t* b, size_t len);
