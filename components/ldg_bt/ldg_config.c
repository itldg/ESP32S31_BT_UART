#include "ldg_internal.h"

#include <string.h>

#include "esp_log.h"
#include "nvs.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#define TAG "ldg_cfg"

#define LDG_NVS_NAMESPACE "ldgbt"
#define LDG_NVS_KEY "params"
#define LDG_CFG_VERSION 3

#ifndef CONFIG_LDG_BT_DEFAULT_SPP_NAME
#define CONFIG_LDG_BT_DEFAULT_SPP_NAME "LDG_SPP"
#endif
#ifndef CONFIG_LDG_BT_DEFAULT_BLE_NAME
#define CONFIG_LDG_BT_DEFAULT_BLE_NAME "LDG_BLE"
#endif

ldg_params_t g_ldg;

/* 1:1200 2:2400 3:4800 4:9600 5:19200 6:38400 7:57600 8:115200
   9:128000 A:230400 B:256000 C:460800 D:600000 E:750000 F:1000000 G:921600 */
static const int s_baud_table[] = {
    0, 1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200,
    128000, 230400, 256000, 460800, 600000, 750000, 1000000, 921600,
};

#define LDG_BAUD_MAX ((uint8_t)(sizeof(s_baud_table) / sizeof(s_baud_table[0]) - 1))

static void copy_name(char *dst, const char *src)
{
  strncpy(dst, src, LDG_NAME_MAX);
  dst[LDG_NAME_MAX] = 0;
}

void ldg_config_defaults(void)
{
  memset(&g_ldg, 0, sizeof(g_ldg));
  g_ldg.version = LDG_CFG_VERSION;

  g_ldg.btmode = 1;
  copy_name(g_ldg.name_spp, CONFIG_LDG_BT_DEFAULT_SPP_NAME);
  copy_name(g_ldg.name_ble, CONFIG_LDG_BT_DEFAULT_BLE_NAME);

  g_ldg.pin = 1234;
  g_ldg.type = 0;
  g_ldg.baud = 4;
  g_ldg.parity = 0;
  g_ldg.enlog = 1;
  g_ldg.mtu = 0;
  g_ldg.batt = 100;

  g_ldg.uuid_svc = 0xFFE0;
  g_ldg.uuid_char = 0xFFE1;
  g_ldg.uuid_write = 0xFFE2;

  static const uint8_t svc128[16] = {
      0xE7, 0x81, 0x0A, 0x71, 0x73, 0xAE, 0x49, 0x9D,
      0x8C, 0x15, 0xFA, 0xA9, 0xAE, 0xF0, 0xC3, 0xF2};
  static const uint8_t trx128[16] = {
      0xBE, 0xF8, 0xD6, 0xC9, 0x9C, 0x21, 0x4C, 0x9E,
      0xB6, 0x32, 0xBD, 0x58, 0xC1, 0x00, 0x9F, 0x9F};
  memcpy(g_ldg.uuid_svc128, svc128, sizeof(svc128));
  memcpy(g_ldg.uuid_trx128, trx128, sizeof(trx128));

  /* 主机侧默认与自身的 GATT 服务一致, 两台同款固件之间可直接互连 */
  g_ldg.uuid_c_svc_len = 2;
  g_ldg.uuid_c_write_len = 2;
  g_ldg.uuid_c_noti_len = 2;
  g_ldg.uuid_c_svc = 0xFFE0;
  g_ldg.uuid_c_write = 0xFFE2;
  g_ldg.uuid_c_noti = 0xFFE1;

  g_ldg.band_count = 0;
}

static bool uuids_valid(uint16_t svc, uint16_t chr, uint16_t write)
{
  return svc != 0 && chr != 0 && write != 0 && svc != chr && chr != write && svc != write;
}

static void config_validate(void)
{
  if (g_ldg.btmode > 4)
    g_ldg.btmode = 1;

  g_ldg.name_spp[LDG_NAME_MAX] = 0;
  g_ldg.name_ble[LDG_NAME_MAX] = 0;
  if (strlen(g_ldg.name_spp) < 2)
    copy_name(g_ldg.name_spp, CONFIG_LDG_BT_DEFAULT_SPP_NAME);
  if (strlen(g_ldg.name_ble) < 1)
    copy_name(g_ldg.name_ble, CONFIG_LDG_BT_DEFAULT_BLE_NAME);

  if (g_ldg.pin > 999999)
    g_ldg.pin = 1234;
  if (g_ldg.type > 1)
    g_ldg.type = 0;
  if (g_ldg.baud < 1 || g_ldg.baud > LDG_BAUD_MAX)
    g_ldg.baud = 4;
  if (g_ldg.parity > 2)
    g_ldg.parity = 0;
  if (g_ldg.enlog > 1)
    g_ldg.enlog = 1;
  if (g_ldg.mtu > 1)
    g_ldg.mtu = 0;
  if (g_ldg.batt > 100)
    g_ldg.batt = 100;

  if (!uuids_valid(g_ldg.uuid_svc, g_ldg.uuid_char, g_ldg.uuid_write))
  {
    g_ldg.uuid_svc = 0xFFE0;
    g_ldg.uuid_char = 0xFFE1;
    g_ldg.uuid_write = 0xFFE2;
  }

  if (g_ldg.band_count > LDG_BAND_MAX)
    g_ldg.band_count = LDG_BAND_MAX;

  /* 主机侧 UUID: 长度只能是 2 或 16, 16 位时不能为 0 且三者不能相同 */
  if (g_ldg.uuid_c_svc_len != 16 && g_ldg.uuid_c_svc_len != 2)
    g_ldg.uuid_c_svc_len = 2;
  if (g_ldg.uuid_c_write_len != 16 && g_ldg.uuid_c_write_len != 2)
    g_ldg.uuid_c_write_len = 2;
  if (g_ldg.uuid_c_noti_len != 16 && g_ldg.uuid_c_noti_len != 2)
    g_ldg.uuid_c_noti_len = 2;

  bool c16 = g_ldg.uuid_c_svc_len == 2 && g_ldg.uuid_c_write_len == 2 && g_ldg.uuid_c_noti_len == 2;
  if (c16 && (g_ldg.uuid_c_svc == 0 || g_ldg.uuid_c_write == 0 || g_ldg.uuid_c_noti == 0 ||
              g_ldg.uuid_c_svc == g_ldg.uuid_c_write || g_ldg.uuid_c_svc == g_ldg.uuid_c_noti ||
              g_ldg.uuid_c_write == g_ldg.uuid_c_noti))
  {
    g_ldg.uuid_c_svc = 0xFFE0;
    g_ldg.uuid_c_write = 0xFFE2;
    g_ldg.uuid_c_noti = 0xFFE1;
  }
}

void ldg_config_load(void)
{
  ldg_config_defaults();

  nvs_handle_t handle;
  if (nvs_open(LDG_NVS_NAMESPACE, NVS_READONLY, &handle) != ESP_OK)
  {
    ESP_LOGI(TAG, "no saved parameters, using defaults");
    return;
  }

  ldg_params_t saved;
  size_t size = sizeof(saved);
  esp_err_t err = nvs_get_blob(handle, LDG_NVS_KEY, &saved, &size);
  nvs_close(handle);

  if (err != ESP_OK || size != sizeof(saved) || saved.version != LDG_CFG_VERSION)
  {
    ESP_LOGI(TAG, "saved parameters invalid, using defaults");
    return;
  }

  g_ldg = saved;
  config_validate();
  ESP_LOGI(TAG, "parameters loaded from NVS");
}

void ldg_config_save(void)
{
  nvs_handle_t handle;
  esp_err_t err = nvs_open(LDG_NVS_NAMESPACE, NVS_READWRITE, &handle);
  if (err != ESP_OK)
  {
    ESP_LOGE(TAG, "nvs_open failed: %s", esp_err_to_name(err));
    return;
  }

  g_ldg.version = LDG_CFG_VERSION;
  err = nvs_set_blob(handle, LDG_NVS_KEY, &g_ldg, sizeof(g_ldg));
  if (err == ESP_OK)
  {
    err = nvs_commit(handle);
  }
  nvs_close(handle);

  if (err != ESP_OK)
  {
    ESP_LOGE(TAG, "save parameters failed: %s", esp_err_to_name(err));
  }
}

int ldg_baud_to_value(uint8_t idx)
{
  if (idx < 1 || idx > LDG_BAUD_MAX)
  {
    idx = 4;
  }
  return s_baud_table[idx];
}

char ldg_baud_to_char(uint8_t idx)
{
  if (idx < 1 || idx > LDG_BAUD_MAX)
  {
    idx = 4;
  }
  if (idx <= 9)
  {
    return (char)('0' + idx);
  }
  if (idx <= 15)
  {
    return (char)('A' + idx - 10);
  }
  return 'G';
}
