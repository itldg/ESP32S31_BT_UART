#pragma once
#include <stdio.h>

/* 用 if (0) 引用参数, 避免 -Wunused 告警, 同时不产生输出 */
#define ESP_LOGD(tag, fmt, ...) \
  do                            \
  {                             \
    if (0)                      \
    {                           \
      printf(fmt, ##__VA_ARGS__); \
    }                           \
  } while (0)
#define ESP_LOGI(tag, fmt, ...) ESP_LOGD(tag, fmt, ##__VA_ARGS__)
#define ESP_LOGW(tag, fmt, ...) ESP_LOGD(tag, fmt, ##__VA_ARGS__)
#define ESP_LOGE(tag, fmt, ...) ESP_LOGD(tag, fmt, ##__VA_ARGS__)

typedef enum
{
  ESP_LOG_NONE,
  ESP_LOG_ERROR,
  ESP_LOG_WARN,
  ESP_LOG_INFO,
  ESP_LOG_DEBUG,
  ESP_LOG_VERBOSE,
} esp_log_level_t;

static inline void esp_log_level_set(const char *tag, esp_log_level_t level)
{
  (void)tag;
  (void)level;
}
