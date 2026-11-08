#pragma once
#include <cstdio>
extern bool g_verbose;
#define ESP_LOG_(lvl, tag, fmt, ...) \
  do { \
    (void) (tag); \
    if (g_verbose) \
      std::printf("    [%s] " fmt "\n", lvl, ##__VA_ARGS__); \
  } while (0)
#define ESP_LOGE(tag, fmt, ...) ESP_LOG_("E", tag, fmt, ##__VA_ARGS__)
#define ESP_LOGW(tag, fmt, ...) ESP_LOG_("W", tag, fmt, ##__VA_ARGS__)
#define ESP_LOGI(tag, fmt, ...) ESP_LOG_("I", tag, fmt, ##__VA_ARGS__)
#define ESP_LOGD(tag, fmt, ...) ESP_LOG_("D", tag, fmt, ##__VA_ARGS__)
#define ESP_LOGV(tag, fmt, ...) \
  do { \
  } while (0)
#define ESP_LOGCONFIG(tag, fmt, ...) ESP_LOG_("C", tag, fmt, ##__VA_ARGS__)
#define YESNO(b) ((b) ? "YES" : "NO")
