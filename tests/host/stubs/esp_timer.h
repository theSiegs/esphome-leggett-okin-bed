#pragma once
// Host stub: a fake clock and periodic timer driven by the test.
#include <cstdint>
typedef struct fake_timer *esp_timer_handle_t;
typedef void (*esp_timer_cb_t)(void *arg);
typedef enum { ESP_TIMER_TASK = 0 } esp_timer_dispatch_t;
typedef struct {
  esp_timer_cb_t callback;
  void *arg;
  esp_timer_dispatch_t dispatch_method;
  const char *name;
  bool skip_unhandled_events;
} esp_timer_create_args_t;
typedef int esp_err_t;
#define ESP_OK 0
#define ESP_FAIL -1
int64_t esp_timer_get_time();
esp_err_t esp_timer_create(const esp_timer_create_args_t *args, esp_timer_handle_t *out);
esp_err_t esp_timer_start_periodic(esp_timer_handle_t t, uint64_t period_us);
esp_err_t esp_timer_restart(esp_timer_handle_t t, uint64_t period_us);
