#pragma once

#include <stdint.h>

typedef int esp_err_t;

#ifndef ESP_OK
#define ESP_OK 0
#endif

static inline const char *esp_err_to_name(esp_err_t err)
{
  (void)err;
  return "err";
}
