#pragma once
#include <cstdint>
#include "esp_timer.h"
namespace esphome {
inline uint32_t millis() { return uint32_t(esp_timer_get_time() / 1000); }
}  // namespace esphome
