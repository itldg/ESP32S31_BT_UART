#pragma once

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
  GPIO_MODE_DISABLE = 0,
  GPIO_MODE_INPUT,
  GPIO_MODE_OUTPUT,
} gpio_mode_t;

typedef enum
{
  GPIO_PULLUP_DISABLE = 0,
  GPIO_PULLUP_ENABLE,
} gpio_pullup_t;

typedef enum
{
  GPIO_PULLDOWN_DISABLE = 0,
  GPIO_PULLDOWN_ENABLE,
} gpio_pulldown_t;

typedef enum
{
  GPIO_INTR_DISABLE = 0,
} gpio_int_type_t;

typedef struct
{
  uint64_t pin_bit_mask;
  gpio_mode_t mode;
  gpio_pullup_t pull_up_en;
  gpio_pulldown_t pull_down_en;
  gpio_int_type_t intr_type;
} gpio_config_t;

typedef int esp_err_t;
#ifndef ESP_OK
#define ESP_OK 0
#endif

/* 测试里可以改这个值模拟 BOOT 键: 0 = 按下, 1 = 松开 */
extern int g_test_at_key_level;

static inline esp_err_t gpio_config(const gpio_config_t *cfg)
{
  (void)cfg;
  return ESP_OK;
}

static inline int gpio_get_level(int gpio_num)
{
  (void)gpio_num;
  return g_test_at_key_level;
}
