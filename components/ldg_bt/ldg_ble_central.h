#pragma once

#include "esp_gap_ble_api.h"

/**
 * ldg_ble.c 的 GAP 回调把扫描相关事件转给 BLE 主机模块
 * (Bluedroid 只允许注册一个 GAP BLE 回调, 所以由 ldg_ble.c 统一转发)
 */
void ldg_ble_central_gap_event(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param);
