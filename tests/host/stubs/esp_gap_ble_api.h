#pragma once
#include <cstdint>
#include "esp_timer.h"
typedef uint8_t esp_bd_addr_t[6];
typedef enum { ESP_GAP_BLE_AUTH_CMPL_EVT = 8, ESP_GAP_BLE_OTHER = 99 } esp_gap_ble_cb_event_t;
typedef struct {
  struct {
    struct {
      esp_bd_addr_t bd_addr;
      bool success;
      uint8_t fail_reason;
    } auth_cmpl;
  } ble_security;
} esp_ble_gap_cb_param_t;
typedef struct {
  esp_bd_addr_t bd_addr;
} esp_ble_bond_dev_t;
int esp_ble_get_bond_device_num();
esp_err_t esp_ble_get_bond_device_list(int *num, esp_ble_bond_dev_t *list);
esp_err_t esp_ble_remove_bond_device(uint8_t *bda);
