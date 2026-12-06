#include "hmac_sha256.h"

#include <string.h>

namespace {

// FIPS 180-4 SHA-256 64라운드 상수 테이블.
constexpr uint32_t kRoundConstants[64] = {
    0x428a2f98u, 0x71374491u, 0xb5c0fbcfu, 0xe9b5dba5u, 0x3956c25bu, 0x59f111f1u, 0x923f82a4u,
    0xab1c5ed5u, 0xd807aa98u, 0x12835b01u, 0x243185beu, 0x550c7dc3u, 0x72be5d74u, 0x80deb1feu,
    0x9bdc06a7u, 0xc19bf174u, 0xe49b69c1u, 0xefbe4786u, 0x0fc19dc6u, 0x240ca1ccu, 0x2de92c6fu,
    0x4a7484aau, 0x5cb0a9dcu, 0x76f988dau, 0x983e5152u, 0xa831c66du, 0xb00327c8u, 0xbf597fc7u,
    0xc6e00bf3u, 0xd5a79147u, 0x06ca6351u, 0x14292967u, 0x27b70a85u, 0x2e1b2138u, 0x4d2c6dfcu,
    0x53380d13u, 0x650a7354u, 0x766a0abbu, 0x81c2c92eu, 0x92722c85u, 0xa2bfe8a1u, 0xa81a664bu,
    0xc24b8b70u, 0xc76c51a3u, 0xd192e819u, 0xd6990624u, 0xf40e3585u, 0x106aa070u, 0x19a4c116u,
    0x1e376c08u, 0x2748774cu, 0x34b0bcb5u, 0x391c0cb3u, 0x4ed8aa4au, 0x5b9cca4fu, 0x682e6ff3u,
    0x748f82eeu, 0x78a5636fu, 0x84c87814u, 0x8cc70208u, 0x90befffau, 0xa4506cebu, 0xbef9a3f7u,
    0xc67178f2u,
};

inline uint32_t rotr32(uint32_t x, unsigned int n) { return (x >> n) | (x << (32u - n)); }

inline uint32_t ch(uint32_t x, uint32_t y, uint32_t z) { return (x & y) ^ (~x & z); }

inline uint32_t maj(uint32_t x, uint32_t y, uint32_t z) { return (x & y) ^ (x & z) ^ (y & z); }

inline uint32_t bigSigma0(uint32_t x) { return rotr32(x, 2) ^ rotr32(x, 13) ^ rotr32(x, 22); }

inline uint32_t bigSigma1(uint32_t x) { return rotr32(x, 6) ^ rotr32(x, 11) ^ rotr32(x, 25); }

inline uint32_t smallSigma0(uint32_t x) { return rotr32(x, 7) ^ rotr32(x, 18) ^ (x >> 3); }

inline uint32_t smallSigma1(uint32_t x) { return rotr32(x, 17) ^ rotr32(x, 19) ^ (x >> 10); }

// 컴파일러가 민감한 중간 버퍼 초기화를 생략하지 못하도록 volatile 포인터로 덮어쓴다.
void secureZero(void* ptr, size_t len) {
  volatile uint8_t* p = static_cast<volatile uint8_t*>(ptr);
  for (size_t i = 0; i < len; ++i) {
    p[i] = 0;
  }
}

void sha256Transform(uint32_t state[8], const uint8_t block[kSha256BlockBytes]) {
  uint32_t w[64];
  for (size_t i = 0; i < 16; ++i) {
    w[i] = (static_cast<uint32_t>(block[i * 4]) << 24) |
           (static_cast<uint32_t>(block[i * 4 + 1]) << 16) |
           (static_cast<uint32_t>(block[i * 4 + 2]) << 8) |
           static_cast<uint32_t>(block[i * 4 + 3]);
  }
  for (size_t i = 16; i < 64; ++i) {
    w[i] = smallSigma1(w[i - 2]) + w[i - 7] + smallSigma0(w[i - 15]) + w[i - 16];
  }

  uint32_t a = state[0];
  uint32_t b = state[1];
  uint32_t c = state[2];
  uint32_t d = state[3];
  uint32_t e = state[4];
  uint32_t f = state[5];
  uint32_t g = state[6];
  uint32_t h = state[7];

  for (size_t i = 0; i < 64; ++i) {
    const uint32_t t1 = h + bigSigma1(e) + ch(e, f, g) + kRoundConstants[i] + w[i];
    const uint32_t t2 = bigSigma0(a) + maj(a, b, c);
    h = g;
    g = f;
    f = e;
    e = d + t1;
    d = c;
    c = b;
    b = a;
    a = t1 + t2;
  }

  state[0] += a;
  state[1] += b;
  state[2] += c;
  state[3] += d;
  state[4] += e;
  state[5] += f;
  state[6] += g;
  state[7] += h;

  secureZero(w, sizeof(w));
}

}  // namespace

void sha256Init(Sha256Ctx& ctx) {
  ctx.state[0] = 0x6a09e667u;
  ctx.state[1] = 0xbb67ae85u;
  ctx.state[2] = 0x3c6ef372u;
  ctx.state[3] = 0xa54ff53au;
  ctx.state[4] = 0x510e527fu;
  ctx.state[5] = 0x9b05688cu;
  ctx.state[6] = 0x1f83d9abu;
  ctx.state[7] = 0x5be0cd19u;
  ctx.totalBits = 0;
  ctx.bufLen = 0;
}

void sha256Update(Sha256Ctx& ctx, const uint8_t* data, size_t len) {
  if (len == 0 || data == nullptr) {
    return;
  }

  ctx.totalBits += static_cast<uint64_t>(len) * 8u;

  if (ctx.bufLen > 0) {
    size_t take = kSha256BlockBytes - ctx.bufLen;
    if (take > len) {
      take = len;
    }
    memcpy(ctx.buf + ctx.bufLen, data, take);
    ctx.bufLen += take;
    data += take;
    len -= take;
    if (ctx.bufLen == kSha256BlockBytes) {
      sha256Transform(ctx.state, ctx.buf);
      ctx.bufLen = 0;
    }
  }

  while (len >= kSha256BlockBytes) {
    sha256Transform(ctx.state, data);
    data += kSha256BlockBytes;
    len -= kSha256BlockBytes;
  }

  if (len > 0) {
    memcpy(ctx.buf, data, len);
    ctx.bufLen = len;
  }
}

void sha256Final(Sha256Ctx& ctx, uint8_t out[kSha256DigestBytes]) {
  const uint64_t bitLen = ctx.totalBits;

  ctx.buf[ctx.bufLen++] = 0x80u;
  if (ctx.bufLen > 56) {
    memset(ctx.buf + ctx.bufLen, 0, kSha256BlockBytes - ctx.bufLen);
    sha256Transform(ctx.state, ctx.buf);
    ctx.bufLen = 0;
  }
  memset(ctx.buf + ctx.bufLen, 0, 56 - ctx.bufLen);

  for (size_t i = 0; i < 8; ++i) {
    ctx.buf[56 + i] = static_cast<uint8_t>((bitLen >> ((7 - i) * 8)) & 0xffu);
  }
  sha256Transform(ctx.state, ctx.buf);

  for (size_t i = 0; i < 8; ++i) {
    out[i * 4] = static_cast<uint8_t>((ctx.state[i] >> 24) & 0xffu);
    out[i * 4 + 1] = static_cast<uint8_t>((ctx.state[i] >> 16) & 0xffu);
    out[i * 4 + 2] = static_cast<uint8_t>((ctx.state[i] >> 8) & 0xffu);
    out[i * 4 + 3] = static_cast<uint8_t>(ctx.state[i] & 0xffu);
  }

  secureZero(&ctx, sizeof(ctx));
}

void hmacSha256Init(HmacSha256Ctx& ctx, const uint8_t* key, size_t keyLen) {
  uint8_t keyBlock[kSha256BlockBytes];
  memset(keyBlock, 0, sizeof(keyBlock));

  if (key != nullptr && keyLen > 0) {
    if (keyLen > kSha256BlockBytes) {
      // RFC 2104: 블록 크기(64B)를 넘는 키는 먼저 SHA-256으로 32B 요약한 뒤 0 패딩한다.
      Sha256Ctx keyCtx;
      sha256Init(keyCtx);
      sha256Update(keyCtx, key, keyLen);
      sha256Final(keyCtx, keyBlock);
    } else {
      memcpy(keyBlock, key, keyLen);
    }
  }

  uint8_t pad[kSha256BlockBytes];
  for (size_t i = 0; i < kSha256BlockBytes; ++i) {
    pad[i] = static_cast<uint8_t>(keyBlock[i] ^ 0x36u);
  }
  sha256Init(ctx.inner);
  sha256Update(ctx.inner, pad, kSha256BlockBytes);

  for (size_t i = 0; i < kSha256BlockBytes; ++i) {
    pad[i] = static_cast<uint8_t>(keyBlock[i] ^ 0x5cu);
  }
  sha256Init(ctx.outer);
  sha256Update(ctx.outer, pad, kSha256BlockBytes);

  secureZero(keyBlock, sizeof(keyBlock));
  secureZero(pad, sizeof(pad));
}

void hmacSha256Update(HmacSha256Ctx& ctx, const uint8_t* data, size_t len) {
  sha256Update(ctx.inner, data, len);
}

void hmacSha256Final(HmacSha256Ctx& ctx, uint8_t out[kSha256DigestBytes]) {
  uint8_t innerDigest[kSha256DigestBytes];
  sha256Final(ctx.inner, innerDigest);
  sha256Update(ctx.outer, innerDigest, sizeof(innerDigest));
  sha256Final(ctx.outer, out);

  secureZero(innerDigest, sizeof(innerDigest));
  secureZero(&ctx, sizeof(ctx));
}

void hmacSha256(const uint8_t* key, size_t keyLen, const uint8_t* msg, size_t msgLen,
                uint8_t out[kSha256DigestBytes]) {
  HmacSha256Ctx ctx;
  hmacSha256Init(ctx, key, keyLen);
  hmacSha256Update(ctx, msg, msgLen);
  hmacSha256Final(ctx, out);
}

void bytesToLowerHex(const uint8_t* bytes, size_t len, char* outHex) {
  if (outHex == nullptr) {
    return;
  }
  if (bytes == nullptr && len > 0) {
    outHex[0] = '\0';
    return;
  }
  static constexpr char kHexDigits[] = "0123456789abcdef";
  for (size_t i = 0; i < len; ++i) {
    outHex[i * 2] = kHexDigits[(bytes[i] >> 4) & 0x0fu];
    outHex[i * 2 + 1] = kHexDigits[bytes[i] & 0x0fu];
  }
  outHex[len * 2] = '\0';
}

bool constantTimeEqual(const uint8_t* a, const uint8_t* b, size_t len) {
  if (len == 0) {
    return true;
  }
  if (a == nullptr || b == nullptr) {
    return false;
  }
  volatile uint8_t diff = 0;
  for (size_t i = 0; i < len; ++i) {
    diff = static_cast<uint8_t>(diff | static_cast<uint8_t>(a[i] ^ b[i]));
  }
  return diff == 0;
}
