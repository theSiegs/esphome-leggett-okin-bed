#pragma once
#include <cstring>
#include "esp_gattc_api.h"
#include "esphome/components/esp32_ble_tracker/esp32_ble_tracker.h"
namespace esphome::ble_client {
namespace espbt = esphome::esp32_ble_tracker;
struct BLECharacteristic {
  uint16_t handle;
};
class BLEClient {
 public:
  bool connected() { return this->is_connected; }
  esp_err_t pair() {
    this->pair_calls++;
    return ESP_OK;
  }
  void disconnect() { this->disconnect_calls++; }
  uint8_t *get_remote_bda() { return this->bda; }
  bool check_addr(esp_bd_addr_t &a) { return memcmp(a, this->bda, 6) == 0; }
  uint16_t get_conn_id() const { return 1; }
  BLECharacteristic *get_characteristic(espbt::ESPBTUUID, espbt::ESPBTUUID c) {
    if (c.s == "62741525-52f9-8864-b1ab-3b3a8d65950b")
      return &this->write_chr;
    if (c.s == "62741625-52f9-8864-b1ab-3b3a8d65950b")
      return &this->status_chr;
    if (c.s == "5921")  // 0x1721, the revision selector
      return this->has_selector ? &this->selector_chr : nullptr;
    return nullptr;
  }
  esp_err_t register_for_notify(uint16_t) { return ESP_OK; }
  bool is_connected{true};
  bool has_selector{true};
  int pair_calls{0};
  int disconnect_calls{0};
  uint8_t bda[6]{0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0x01};
  BLECharacteristic write_chr{0x10};
  BLECharacteristic status_chr{0x12};
  BLECharacteristic selector_chr{0x20};
};
class BLEClientNode {
 public:
  virtual ~BLEClientNode() = default;
  virtual void gattc_event_handler(esp_gattc_cb_event_t, esp_gatt_if_t, esp_ble_gattc_cb_param_t *) {}
  virtual void gap_event_handler(esp_gap_ble_cb_event_t, esp_ble_gap_cb_param_t *) {}
  espbt::ClientState node_state{espbt::ClientState::CONNECTED};
  void set_ble_client_parent(BLEClient *p) { this->parent_ = p; }

 protected:
  BLEClient *parent_{nullptr};
};
}  // namespace esphome::ble_client
