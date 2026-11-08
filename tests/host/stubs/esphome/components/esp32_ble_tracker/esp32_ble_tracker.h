#pragma once
#include <cstdint>
#include <cstring>
#include <string>
namespace esphome::esp32_ble_tracker {
enum class ClientState : uint8_t { INIT, IDLE, CONNECTING, CONNECTED, ESTABLISHED };
struct ESPBTUUID {
  std::string s;
  static ESPBTUUID from_raw(const char *d) { return ESPBTUUID{d}; }
  static ESPBTUUID from_uint16(uint16_t u) { return ESPBTUUID{std::to_string(u)}; }
};
}  // namespace esphome::esp32_ble_tracker
