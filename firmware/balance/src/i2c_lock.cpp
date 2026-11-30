#include "i2c_lock.h"

#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>

namespace {

SemaphoreHandle_t i2cMutex = nullptr;

}  // namespace

// 뮤텍스를 한 번만 만든다. xSemaphoreCreateMutex는 우선순위 상속을 지원한다.
bool i2cLockInit() {
  if (i2cMutex == nullptr) {
    i2cMutex = xSemaphoreCreateMutex();
  }
  return i2cMutex != nullptr;
}

I2cGuard::I2cGuard(uint32_t timeoutMs)
    : locked_(i2cMutex != nullptr &&
              xSemaphoreTake(i2cMutex, pdMS_TO_TICKS(timeoutMs)) == pdTRUE) {}

I2cGuard::~I2cGuard() {
  if (locked_) {
    xSemaphoreGive(i2cMutex);
  }
}
