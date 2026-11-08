#pragma once
#include <cstdint>
#include "esp_gap_ble_api.h"
typedef uint8_t esp_gatt_if_t;
#define ESP_GATT_IF_NONE 0xff
typedef enum {
  ESP_GATT_OK = 0,
  ESP_GATT_INSUF_AUTHENTICATION = 5,
  ESP_GATT_INSUF_ENCRYPTION = 0x0f
} esp_gatt_status_t;
typedef enum { ESP_GATT_WRITE_TYPE_NO_RSP = 1, ESP_GATT_WRITE_TYPE_RSP = 2 } esp_gatt_write_type_t;
typedef enum { ESP_GATT_AUTH_REQ_NONE = 0 } esp_gatt_auth_req_t;
typedef enum {
  ESP_GATTC_OPEN_EVT,
  ESP_GATTC_DISCONNECT_EVT,
  ESP_GATTC_CLOSE_EVT,
  ESP_GATTC_SEARCH_CMPL_EVT,
  ESP_GATTC_REG_FOR_NOTIFY_EVT,
  ESP_GATTC_NOTIFY_EVT,
  ESP_GATTC_WRITE_CHAR_EVT,
} esp_gattc_cb_event_t;
typedef union {
  struct {
    esp_gatt_status_t status;
    uint16_t conn_id;
    esp_bd_addr_t remote_bda;
  } open;
  struct {
    esp_bd_addr_t remote_bda;
    uint8_t reason;
  } disconnect;
  struct {
    uint16_t conn_id;
  } close;
  struct {
    uint16_t conn_id;
  } search_cmpl;
  struct {
    uint16_t handle;
  } reg_for_notify;
  struct {
    uint16_t conn_id;
    uint16_t handle;
    uint8_t *value;
    uint16_t value_len;
  } notify;
  struct {
    uint16_t conn_id;
    uint16_t handle;
    esp_gatt_status_t status;
  } write;
} esp_ble_gattc_cb_param_t;
esp_err_t esp_ble_gattc_write_char(esp_gatt_if_t gattc_if, uint16_t conn_id, uint16_t handle, uint16_t len,
                                   uint8_t *value, esp_gatt_write_type_t type, esp_gatt_auth_req_t auth);
