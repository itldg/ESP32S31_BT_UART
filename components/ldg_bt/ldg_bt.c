#include "ldg_bt.h"
#include "ldg_internal.h"

#include "esp_bt.h"
#include "esp_bt_main.h"
#include "esp_log.h"
#include "nvs_flash.h"

#define TAG "ldg_bt"

static esp_err_t bt_stack_start(void)
{
  esp_bt_controller_config_t bt_cfg = BT_CONTROLLER_INIT_CONFIG_DEFAULT();
  esp_err_t err = esp_bt_controller_init(&bt_cfg);
  if (err != ESP_OK)
  {
    ESP_LOGE(TAG, "controller init failed: %s", esp_err_to_name(err));
    return err;
  }

  /* ESP32-S31 同时支持经典蓝牙和 BLE, 用双模控制器, 模式切换只影响上层启动哪个 profile */
  err = esp_bt_controller_enable(ESP_BT_MODE_BTDM);
  if (err != ESP_OK)
  {
    ESP_LOGE(TAG, "controller enable failed: %s", esp_err_to_name(err));
    return err;
  }

  esp_bluedroid_config_t bd_cfg = BT_BLUEDROID_INIT_CONFIG_DEFAULT();
  bd_cfg.ssp_en = (g_ldg.type == 0);
  err = esp_bluedroid_init_with_cfg(&bd_cfg);
  if (err == ESP_OK)
  {
    err = esp_bluedroid_enable();
  }
  if (err != ESP_OK)
  {
    ESP_LOGE(TAG, "bluedroid start failed: %s", esp_err_to_name(err));
  }
  return err;
}

void ldg_bt_start(void)
{
  esp_err_t err = nvs_flash_init();
  if (err == ESP_ERR_NVS_NO_FREE_PAGES || err == ESP_ERR_NVS_NEW_VERSION_FOUND)
  {
    ESP_ERROR_CHECK(nvs_flash_erase());
    err = nvs_flash_init();
  }
  ESP_ERROR_CHECK(err);

  ldg_config_load();
  ldg_at_init();

  if (bt_stack_start() != ESP_OK)
  {
    /* 蓝牙起不来时串口 AT 仍然可用, 便于现场排查 */
    ESP_LOGE(TAG, "Bluetooth stack unavailable");
  }
  else
  {
    ldg_ble_init();
    ldg_ble_central_init();
    ldg_spp_init();
    /* 所有初始化完成后再确认一次 BLE 名字与广播内容: Bluedroid 的 BLE / BR/EDR
     * 名字是两份独立存储, 最后写入才不会被协议栈默认名(ESP-xxxx)顶掉 */
    ldg_ble_refresh_name();
  }

  ldg_uart_init();

  ESP_LOGI(TAG, "LDG SPP+BLE UART v%s started, mode=%u", LDG_BT_VERSION, g_ldg.btmode);
  ESP_LOGI(TAG, "  classic (BR/EDR) name = \"%s\"  <- 手机「蓝牙设置」里的经典蓝牙", g_ldg.name_spp);
  ESP_LOGI(TAG, "  BLE name            = \"%s\"  <- BLE 广播/GATT Device Name", g_ldg.name_ble);
}
