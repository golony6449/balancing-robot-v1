#include "strict_number.h"

#include <cmath>
#include <cstdlib>
#include <cstring>

bool parseUint32Strict(const char* ptr, size_t len, uint32_t& out) {
  if (ptr == nullptr || len == 0 || len > 10) return false;
  uint64_t acc = 0;
  for (size_t i = 0; i < len; ++i) {
    const char c = ptr[i];
    if (c < '0' || c > '9') return false;
    acc = acc * 10u + static_cast<uint64_t>(c - '0');
    if (acc > 0xFFFFFFFFull) return false;
  }
  out = static_cast<uint32_t>(acc);
  return true;
}

bool parseFiniteDecimalFloat(const char* ptr, size_t len, float& out) {
  if (ptr == nullptr || len == 0 || len >= 64) return false;

  const char first = ptr[0];
  if (!((first >= '0' && first <= '9') || first == '+' || first == '-' || first == '.')) {
    return false;
  }

  // 16진 부동소수점(0x / 0X) 차단
  const size_t numStart = (first == '+' || first == '-') ? 1 : 0;
  if (len - numStart >= 2 && ptr[numStart] == '0' &&
      (ptr[numStart + 1] == 'x' || ptr[numStart + 1] == 'X')) {
    return false;
  }

  bool hasDigit = false;
  for (size_t i = 0; i < len; ++i) {
    const char c = ptr[i];
    if (c >= '0' && c <= '9') {
      hasDigit = true;
    } else if (c != '.' && c != '+' && c != '-' && c != 'e' && c != 'E') {
      return false;
    }
  }
  if (!hasDigit) return false;

  char buf[64];
  memcpy(buf, ptr, len);
  buf[len] = '\0';

  char* endPtr = nullptr;
  const float val = strtof(buf, &endPtr);
  if (endPtr != buf + len || !std::isfinite(val)) {
    return false;
  }
  out = (val == 0.0f) ? 0.0f : val;
  return true;
}
