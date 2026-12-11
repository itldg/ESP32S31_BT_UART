#pragma once

#include <stdint.h>
#include <stddef.h>

#include "esp_err.h"

typedef uint32_t nvs_handle_t;

typedef enum
{
  NVS_READONLY,
  NVS_READWRITE,
} nvs_open_mode_t;

#ifndef ESP_ERR_NVS_NOT_FOUND
#define ESP_ERR_NVS_NOT_FOUND 0x1102
#endif

/* 主机测试里由 test_config.c 实现 */
esp_err_t nvs_open(const char *name, nvs_open_mode_t open_mode, nvs_handle_t *out_handle);
void nvs_close(nvs_handle_t handle);
esp_err_t nvs_get_blob(nvs_handle_t handle, const char *key, void *out_value, size_t *length);
esp_err_t nvs_set_blob(nvs_handle_t handle, const char *key, const void *value, size_t length);
esp_err_t nvs_commit(nvs_handle_t handle);
