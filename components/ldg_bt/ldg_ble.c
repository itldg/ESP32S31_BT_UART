#include "ldg_internal.h"
#include "ldg_ble_central.h"

#include <stdio.h>
#include <string.h>

#include "esp_bt.h"
#include "esp_bt_device.h"
#include "esp_gap_ble_api.h"
#include "esp_gatt_common_api.h"
#include "esp_gatts_api.h"
#include "esp_log.h"
#include "esp_mac.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/timers.h"

#define TAG "ldg_ble"

#define LDG_APP_ID 0x55
#define LDG_ATTR_MAX_LEN 512
#define LDG_LOCAL_MTU 185

/* Bluedroid 每张属性表只能有一个 service, 所以 16 位服务和 128 位服务各用一张表 */
enum
{
  IDX16_SVC,
  IDX16_CHAR_RX,
  IDX16_CHAR_RX_VAL,
  IDX16_CHAR_RX_CFG,
  IDX16_CHAR_TX,
  IDX16_CHAR_TX_VAL,
  IDX16_NB,
};

enum
{
  IDX128_SVC,
  IDX128_CHAR,
  IDX128_CHAR_VAL,
  IDX128_CHAR_CFG,
  IDX128_NB,
};

/* create_attr_tab 的 inst_id, 用来区分两张表的完成事件 */
enum
{
  LDG_TAB16 = 0,
  LDG_TAB128 = 1,
};

/* 广播数据分两步配置: 先 adv data, 收到完成事件后再配 scan response */
enum
{
  ADV_PHASE_IDLE = 0,
  ADV_PHASE_DATA,
  ADV_PHASE_SCAN_RSP,
};

static esp_gatts_attr_db_t s_db16[IDX16_NB];
static esp_gatts_attr_db_t s_db128[IDX128_NB];
static uint16_t s_handles16[IDX16_NB];
static uint16_t s_handles128[IDX128_NB];

static uint16_t s_uuid_svc;
static uint16_t s_uuid_char;
static uint16_t s_uuid_write;
static uint8_t s_uuid_svc128[16];  // 小端序, 供协议栈使用
static uint8_t s_uuid_trx128[16];

static const uint16_t s_prim_uuid = ESP_GATT_UUID_PRI_SERVICE;
static const uint16_t s_decl_uuid = ESP_GATT_UUID_CHAR_DECLARE;
static const uint16_t s_ccc_uuid = ESP_GATT_UUID_CHAR_CLIENT_CONFIG;

static uint8_t s_prop_rx;
static uint8_t s_prop_tx;
static uint8_t s_prop_128;
static uint8_t s_rx_value[1] = {0};
static uint8_t s_tx_value[1] = {0};
static uint8_t s_128_value[1] = {0};
static uint8_t s_ccc_rx[2] = {0, 0};
static uint8_t s_ccc_128[2] = {0, 0};

static esp_gatt_if_t s_gatts_if = ESP_GATT_IF_NONE;
static uint16_t s_conn_id;
static esp_bd_addr_t s_remote_bda;
static bool s_connected;
static bool s_notify_rx;
static bool s_notify_128;
static bool s_tab16_done;    /* 16 位服务表创建完成 (成功或失败) */
static bool s_tab128_done;   /* 128 位服务表创建完成 (成功或失败) */
static bool s_svc16_started; /* 16 位服务已启动 */
static bool s_service_started;
static bool s_adv_on;
static bool s_adv_suspended;
static uint8_t s_adv_phase;
static TimerHandle_t s_adv_timer;
static uint16_t s_mtu = 23;
static SemaphoreHandle_t s_tx_mutex;

static uint8_t s_adv_raw[31];
static uint8_t s_scan_raw[31];
static uint8_t s_adv_raw_len;
static uint8_t s_scan_raw_len;

/* BLE 自己的地址类型: 用静态随机地址时, 手机把 BLE 和经典蓝牙当成两台设备 */
static esp_ble_addr_type_t s_own_addr_type = BLE_ADDR_TYPE_PUBLIC;
static esp_bd_addr_t s_rand_addr;
static bool s_use_rand_addr;
static uint8_t s_adv_fail_count;
static bool s_ble_active; /* ldg_ble_init 成功后才允许操作 GAP 名字/广播 */

static void apply_adv_config(void);
static void adv_phase_advance(void);
static void adv_config_send(void);

/* 下发静态随机地址: Bluedroid 把 addr[0] 当作最高字节, 最高两位必须为 11 */
static void set_rand_addr(void)
{
#ifdef CONFIG_LDG_BT_BLE_RANDOM_ADDR
  ldg_ble_get_mac(s_rand_addr);
  s_rand_addr[0] |= 0xC0;

  esp_err_t err = esp_ble_gap_set_rand_addr(s_rand_addr);
  if (err == ESP_OK)
  {
    s_use_rand_addr = true;
  }
  else
  {
    s_use_rand_addr = false;
    ESP_LOGW(TAG, "set BLE static random address failed (%s), using public address",
             esp_err_to_name(err));
  }
#endif
}

/* 广播启动失败时重新下发随机地址: 广告已停, 此时才允许改地址 */
static void reapply_rand_addr(void)
{
  /* 广播/扫描进行中控制器会拒绝改地址(BT_BTM: Advertising or scanning now) */
  if (!s_use_rand_addr || s_adv_on)
  {
    return;
  }
  esp_err_t err = esp_ble_gap_set_rand_addr(s_rand_addr);
  if (err != ESP_OK)
  {
    ESP_LOGW(TAG, "re-apply random address failed: %s", esp_err_to_name(err));
  }
}

/* 随机地址一直不生效时退回公共地址, 至少保证 BLE 可用 */
static void fallback_to_public_addr(void)
{
  if (!s_use_rand_addr)
  {
    return;
  }
  s_use_rand_addr = false;
  s_own_addr_type = BLE_ADDR_TYPE_PUBLIC;
  s_adv_fail_count = 0;
  ESP_LOGW(TAG, "BLE random address unusable, falling back to public address");
}

bool ldg_ble_connected(void)
{
  return s_connected;
}

void ldg_ble_get_mac(uint8_t mac[6])
{
  const uint8_t *addr = esp_bt_dev_get_address();
  if (addr != NULL)
  {
    memcpy(mac, addr, 6);
    return;
  }
  esp_read_mac(mac, ESP_MAC_BT);
}

/* JDY-34S 的 UUID 按大端顺序输入, 协议栈要求小端序 */
static void uuid_to_le(const uint8_t in[16], uint8_t out[16])
{
  for (int i = 0; i < 16; i++)
  {
    out[i] = in[15 - i];
  }
}

/**
 * 广播包: 标志 + 16 位服务 UUID + 完整本地名。
 * 名字必须放在广播包里 —— 手机系统设置和多数 BLE App 用被动扫描, 不会发 SCAN_REQ,
 * 只把名字放在扫描响应里会导致"搜不到设备"。
 * 扫描响应里再放一遍名字, 方便主动扫描的工具直接显示。
 */
static void build_adv_data(void)
{
  size_t name_len = strlen(g_ldg.name_ble);
  if (name_len > LDG_NAME_MAX)
  {
    name_len = LDG_NAME_MAX;
  }

  size_t pos = 0;
  s_adv_raw[pos++] = 0x02;
  s_adv_raw[pos++] = 0x01;
  s_adv_raw[pos++] = 0x06;

  s_adv_raw[pos++] = 0x03;
  s_adv_raw[pos++] = 0x03;
  s_adv_raw[pos++] = (uint8_t)(g_ldg.uuid_svc & 0xFF);
  s_adv_raw[pos++] = (uint8_t)(g_ldg.uuid_svc >> 8);

  size_t room = sizeof(s_adv_raw) - pos - 2;
  size_t adv_name_len = name_len < room ? name_len : room;
  if (adv_name_len > 0)
  {
    s_adv_raw[pos++] = (uint8_t)(adv_name_len + 1);
    s_adv_raw[pos++] = 0x09;
    memcpy(s_adv_raw + pos, g_ldg.name_ble, adv_name_len);
    pos += adv_name_len;
  }
  s_adv_raw_len = (uint8_t)pos;

  s_scan_raw[0] = (uint8_t)(name_len + 1);
  s_scan_raw[1] = 0x09;
  memcpy(s_scan_raw + 2, g_ldg.name_ble, name_len);
  s_scan_raw_len = (uint8_t)(name_len + 2);
}

static void adv_config_send(void)
{
  esp_err_t err;
  if (s_adv_phase == ADV_PHASE_DATA)
  {
    err = esp_ble_gap_config_adv_data_raw(s_adv_raw, s_adv_raw_len);
  }
  else
  {
    err = esp_ble_gap_config_scan_rsp_data_raw(s_scan_raw, s_scan_raw_len);
  }

  if (err != ESP_OK)
  {
    ESP_LOGW(TAG, "config adv data (%d) failed: %s", s_adv_phase, esp_err_to_name(err));
    adv_phase_advance();
  }
}

static void start_adv_if_ready(void)
{
  if (!s_service_started || s_connected || s_adv_suspended || s_adv_phase != ADV_PHASE_IDLE)
  {
    return;
  }

  esp_ble_adv_params_t params = {0};
  params.adv_int_min = 0x0100;  // 160 ms
  params.adv_int_max = 0x0100;
  params.adv_type = ADV_TYPE_IND;
  params.own_addr_type = s_own_addr_type;
  params.channel_map = ADV_CHNL_ALL;
  params.adv_filter_policy = ADV_FILTER_ALLOW_SCAN_ANY_CON_ANY;

  esp_err_t err = esp_ble_gap_start_advertising(&params);
  if (err != ESP_OK)
  {
    ESP_LOGE(TAG, "start advertising failed: %s", esp_err_to_name(err));
    return;
  }

  ESP_LOGI(TAG, "advertising: connectable, interval=160ms, name=\"%s\", adv=%uB, name_in_adv=%d",
           g_ldg.name_ble, s_adv_raw_len, (int)(s_adv_raw_len > 7));
}

static void adv_phase_advance(void)
{
  if (s_adv_phase == ADV_PHASE_DATA)
  {
    s_adv_phase = ADV_PHASE_SCAN_RSP;
    adv_config_send();
    return;
  }

  s_adv_phase = ADV_PHASE_IDLE;
  start_adv_if_ready();
}

static void apply_adv_config(void)
{
  if (!s_service_started || s_adv_suspended)
  {
    return;
  }

  build_adv_data();
  s_adv_phase = ADV_PHASE_DATA;
  adv_config_send();
}

void ldg_ble_suspend_adv(bool suspend)
{
  if (s_adv_suspended == suspend)
  {
    return;
  }

  s_adv_suspended = suspend;
  if (suspend)
  {
    s_adv_phase = ADV_PHASE_IDLE;
    if (s_adv_on)
    {
      esp_ble_gap_stop_advertising();
    }
    return;
  }

  apply_adv_config();
}

void ldg_ble_refresh_name(void)
{
  if (!s_ble_active)
  {
    return;
  }

  /* Bluedroid 的 BLE 与 BR/EDR 名字分开存 (ble_bd_name / bredr_bd_name):
   * 这一份给 BLE 用, GATT Device Name 特征读的也是它 */
  esp_err_t err = esp_ble_gap_set_device_name(g_ldg.name_ble);
  if (err != ESP_OK)
  {
    ESP_LOGW(TAG, "set BLE device name failed: %s", esp_err_to_name(err));
  }

  build_adv_data();

  if (s_adv_suspended)
  {
    return;
  }

  if (s_adv_on)
  {
    esp_ble_gap_stop_advertising();
    return;
  }

  apply_adv_config();
}

static void adv_watchdog_cb(TimerHandle_t timer)
{
  (void)timer;

  if (s_connected || s_adv_suspended || !s_service_started || s_adv_on)
  {
    return;
  }

  /* 广播没跑起来(配置被拒绝/意外停止)时自愈, 否则设备会彻底搜不到 */
  ESP_LOGW(TAG, "advertising is not running, retrying");
  apply_adv_config();
}

void ldg_ble_notify(const uint8_t *data, size_t len)
{
  if (!s_connected || s_gatts_if == ESP_GATT_IF_NONE || data == NULL || len == 0)
  {
    return;
  }
  if (!s_notify_rx && !s_notify_128)
  {
    return;
  }

  size_t chunk = (s_mtu > 3) ? (size_t)(s_mtu - 3) : 20;
  if (chunk > LDG_ATTR_MAX_LEN)
  {
    chunk = LDG_ATTR_MAX_LEN;
  }

  if (s_tx_mutex != NULL)
  {
    xSemaphoreTake(s_tx_mutex, portMAX_DELAY);
  }

  for (size_t offset = 0; offset < len;)
  {
    size_t send_len = len - offset;
    if (send_len > chunk)
    {
      send_len = chunk;
    }

    bool sent = false;
    for (int retry = 0; retry < 2 && !sent; retry++)
    {
      if (s_notify_rx &&
          esp_ble_gatts_send_indicate(s_gatts_if, s_conn_id, s_handles16[IDX16_CHAR_RX_VAL],
                                      (uint16_t)send_len, (uint8_t *)(data + offset), false) == ESP_OK)
      {
        sent = true;
      }
      if (s_notify_128 &&
          esp_ble_gatts_send_indicate(s_gatts_if, s_conn_id, s_handles128[IDX128_CHAR_VAL],
                                      (uint16_t)send_len, (uint8_t *)(data + offset), false) == ESP_OK)
      {
        sent = true;
      }
      if (!sent)
      {
        vTaskDelay(pdMS_TO_TICKS(10));
      }
    }
    if (!sent)
    {
      ESP_LOGW(TAG, "notify queue full, drop %u bytes", (unsigned)send_len);
      break;
    }
    offset += send_len;
  }

  if (s_tx_mutex != NULL)
  {
    xSemaphoreGive(s_tx_mutex);
  }
}

void ldg_ble_disconnect(void)
{
  if (s_connected)
  {
    esp_ble_gap_disconnect(s_remote_bda);
  }
}

static void build_attr_db(void)
{
  memset(s_db16, 0, sizeof(s_db16));
  memset(s_db128, 0, sizeof(s_db128));

  /* ---- 第一张表: 16 位服务 + 通知特征 + 写入特征 ---- */
  s_db16[IDX16_SVC].attr_control.auto_rsp = ESP_GATT_AUTO_RSP;
  s_db16[IDX16_SVC].att_desc.uuid_length = ESP_UUID_LEN_16;
  s_db16[IDX16_SVC].att_desc.uuid_p = (uint8_t *)&s_prim_uuid;
  s_db16[IDX16_SVC].att_desc.perm = ESP_GATT_PERM_READ;
  s_db16[IDX16_SVC].att_desc.max_length = sizeof(uint16_t);
  s_db16[IDX16_SVC].att_desc.length = sizeof(uint16_t);
  s_db16[IDX16_SVC].att_desc.value = (uint8_t *)&s_uuid_svc;

  s_prop_rx = ESP_GATT_CHAR_PROP_BIT_READ | ESP_GATT_CHAR_PROP_BIT_NOTIFY;
  s_db16[IDX16_CHAR_RX].attr_control.auto_rsp = ESP_GATT_AUTO_RSP;
  s_db16[IDX16_CHAR_RX].att_desc.uuid_length = ESP_UUID_LEN_16;
  s_db16[IDX16_CHAR_RX].att_desc.uuid_p = (uint8_t *)&s_decl_uuid;
  s_db16[IDX16_CHAR_RX].att_desc.perm = ESP_GATT_PERM_READ;
  s_db16[IDX16_CHAR_RX].att_desc.max_length = sizeof(uint8_t);
  s_db16[IDX16_CHAR_RX].att_desc.length = sizeof(uint8_t);
  s_db16[IDX16_CHAR_RX].att_desc.value = &s_prop_rx;

  s_db16[IDX16_CHAR_RX_VAL].attr_control.auto_rsp = ESP_GATT_AUTO_RSP;
  s_db16[IDX16_CHAR_RX_VAL].att_desc.uuid_length = ESP_UUID_LEN_16;
  s_db16[IDX16_CHAR_RX_VAL].att_desc.uuid_p = (uint8_t *)&s_uuid_char;
  s_db16[IDX16_CHAR_RX_VAL].att_desc.perm = ESP_GATT_PERM_READ;
  s_db16[IDX16_CHAR_RX_VAL].att_desc.max_length = LDG_ATTR_MAX_LEN;
  s_db16[IDX16_CHAR_RX_VAL].att_desc.length = sizeof(s_rx_value);
  s_db16[IDX16_CHAR_RX_VAL].att_desc.value = s_rx_value;

  s_db16[IDX16_CHAR_RX_CFG].attr_control.auto_rsp = ESP_GATT_AUTO_RSP;
  s_db16[IDX16_CHAR_RX_CFG].att_desc.uuid_length = ESP_UUID_LEN_16;
  s_db16[IDX16_CHAR_RX_CFG].att_desc.uuid_p = (uint8_t *)&s_ccc_uuid;
  s_db16[IDX16_CHAR_RX_CFG].att_desc.perm = ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE;
  s_db16[IDX16_CHAR_RX_CFG].att_desc.max_length = sizeof(s_ccc_rx);
  s_db16[IDX16_CHAR_RX_CFG].att_desc.length = sizeof(s_ccc_rx);
  s_db16[IDX16_CHAR_RX_CFG].att_desc.value = s_ccc_rx;

  s_prop_tx = ESP_GATT_CHAR_PROP_BIT_WRITE | ESP_GATT_CHAR_PROP_BIT_WRITE_NR;
  s_db16[IDX16_CHAR_TX].attr_control.auto_rsp = ESP_GATT_AUTO_RSP;
  s_db16[IDX16_CHAR_TX].att_desc.uuid_length = ESP_UUID_LEN_16;
  s_db16[IDX16_CHAR_TX].att_desc.uuid_p = (uint8_t *)&s_decl_uuid;
  s_db16[IDX16_CHAR_TX].att_desc.perm = ESP_GATT_PERM_READ;
  s_db16[IDX16_CHAR_TX].att_desc.max_length = sizeof(uint8_t);
  s_db16[IDX16_CHAR_TX].att_desc.length = sizeof(uint8_t);
  s_db16[IDX16_CHAR_TX].att_desc.value = &s_prop_tx;

  s_db16[IDX16_CHAR_TX_VAL].attr_control.auto_rsp = ESP_GATT_AUTO_RSP;
  s_db16[IDX16_CHAR_TX_VAL].att_desc.uuid_length = ESP_UUID_LEN_16;
  s_db16[IDX16_CHAR_TX_VAL].att_desc.uuid_p = (uint8_t *)&s_uuid_write;
  s_db16[IDX16_CHAR_TX_VAL].att_desc.perm = ESP_GATT_PERM_WRITE;
  s_db16[IDX16_CHAR_TX_VAL].att_desc.max_length = LDG_ATTR_MAX_LEN;
  s_db16[IDX16_CHAR_TX_VAL].att_desc.length = sizeof(s_tx_value);
  s_db16[IDX16_CHAR_TX_VAL].att_desc.value = s_tx_value;

  /* ---- 第二张表: 128 位服务 + 透传特征 (通知 + 无响应写入) ---- */
  s_db128[IDX128_SVC].attr_control.auto_rsp = ESP_GATT_AUTO_RSP;
  s_db128[IDX128_SVC].att_desc.uuid_length = ESP_UUID_LEN_16;
  s_db128[IDX128_SVC].att_desc.uuid_p = (uint8_t *)&s_prim_uuid;
  s_db128[IDX128_SVC].att_desc.perm = ESP_GATT_PERM_READ;
  s_db128[IDX128_SVC].att_desc.max_length = ESP_UUID_LEN_128;
  s_db128[IDX128_SVC].att_desc.length = ESP_UUID_LEN_128;
  s_db128[IDX128_SVC].att_desc.value = s_uuid_svc128;

  s_prop_128 = ESP_GATT_CHAR_PROP_BIT_READ | ESP_GATT_CHAR_PROP_BIT_WRITE |
               ESP_GATT_CHAR_PROP_BIT_WRITE_NR | ESP_GATT_CHAR_PROP_BIT_NOTIFY;
  s_db128[IDX128_CHAR].attr_control.auto_rsp = ESP_GATT_AUTO_RSP;
  s_db128[IDX128_CHAR].att_desc.uuid_length = ESP_UUID_LEN_16;
  s_db128[IDX128_CHAR].att_desc.uuid_p = (uint8_t *)&s_decl_uuid;
  s_db128[IDX128_CHAR].att_desc.perm = ESP_GATT_PERM_READ;
  s_db128[IDX128_CHAR].att_desc.max_length = sizeof(uint8_t);
  s_db128[IDX128_CHAR].att_desc.length = sizeof(uint8_t);
  s_db128[IDX128_CHAR].att_desc.value = &s_prop_128;

  s_db128[IDX128_CHAR_VAL].attr_control.auto_rsp = ESP_GATT_AUTO_RSP;
  s_db128[IDX128_CHAR_VAL].att_desc.uuid_length = ESP_UUID_LEN_128;
  s_db128[IDX128_CHAR_VAL].att_desc.uuid_p = s_uuid_trx128;
  s_db128[IDX128_CHAR_VAL].att_desc.perm = ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE;
  s_db128[IDX128_CHAR_VAL].att_desc.max_length = LDG_ATTR_MAX_LEN;
  s_db128[IDX128_CHAR_VAL].att_desc.length = sizeof(s_128_value);
  s_db128[IDX128_CHAR_VAL].att_desc.value = s_128_value;

  s_db128[IDX128_CHAR_CFG].attr_control.auto_rsp = ESP_GATT_AUTO_RSP;
  s_db128[IDX128_CHAR_CFG].att_desc.uuid_length = ESP_UUID_LEN_16;
  s_db128[IDX128_CHAR_CFG].att_desc.uuid_p = (uint8_t *)&s_ccc_uuid;
  s_db128[IDX128_CHAR_CFG].att_desc.perm = ESP_GATT_PERM_READ | ESP_GATT_PERM_WRITE;
  s_db128[IDX128_CHAR_CFG].att_desc.max_length = sizeof(s_ccc_128);
  s_db128[IDX128_CHAR_CFG].att_desc.length = sizeof(s_ccc_128);
  s_db128[IDX128_CHAR_CFG].att_desc.value = s_ccc_128;
}

static void gap_event_handler(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
  switch (event)
  {
  case ESP_GAP_BLE_ADV_DATA_RAW_SET_COMPLETE_EVT:
    if (s_adv_phase == ADV_PHASE_DATA)
    {
      adv_phase_advance();
    }
    break;

  case ESP_GAP_BLE_SCAN_RSP_DATA_RAW_SET_COMPLETE_EVT:
    if (s_adv_phase == ADV_PHASE_SCAN_RSP)
    {
      adv_phase_advance();
    }
    break;

  case ESP_GAP_BLE_ADV_START_COMPLETE_EVT:
    s_adv_on = (param->adv_start_cmpl.status == ESP_BT_STATUS_SUCCESS);
    if (s_adv_on)
    {
      s_adv_fail_count = 0;
    }
    else
    {
      ESP_LOGE(TAG, "advertising start failed, status=%d", param->adv_start_cmpl.status);
      s_adv_fail_count++;
      /* 随机地址没生效时光看门狗重试没用: 先补下发, 连续失败则退回公共地址 */
      if (s_adv_fail_count >= 2)
      {
        fallback_to_public_addr();
      }
      else
      {
        reapply_rand_addr();
      }
    }
    break;

  case ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT:
    s_adv_on = false;
    if (!s_adv_suspended)
    {
      apply_adv_config();
    }
    break;

  case ESP_GAP_BLE_UPDATE_CONN_PARAMS_EVT:
    ESP_LOGI(TAG, "conn params updated, status=%d interval=%d latency=%d timeout=%d",
             param->update_conn_params.status,
             param->update_conn_params.conn_int,
             param->update_conn_params.latency,
             param->update_conn_params.timeout);
    break;

  /* 随机地址下发结果 */
  case ESP_GAP_BLE_SET_STATIC_RAND_ADDR_EVT:
    if (param->set_rand_addr_cmpl.status == ESP_BT_STATUS_SUCCESS)
    {
      ESP_LOGI(TAG, "BLE address (static random) = %02x%02x%02x%02x%02x%02x",
               s_rand_addr[0], s_rand_addr[1], s_rand_addr[2],
               s_rand_addr[3], s_rand_addr[4], s_rand_addr[5]);
    }
    else
    {
      ESP_LOGE(TAG, "set random address failed, status=%d", param->set_rand_addr_cmpl.status);
      fallback_to_public_addr();
    }
    break;

  /* 扫描相关事件属于 BLE 主机模块, 由它统一处理 */
  case ESP_GAP_BLE_SCAN_PARAM_SET_COMPLETE_EVT:
  case ESP_GAP_BLE_SCAN_RESULT_EVT:
  case ESP_GAP_BLE_SCAN_START_COMPLETE_EVT:
  case ESP_GAP_BLE_SCAN_STOP_COMPLETE_EVT:
    ldg_ble_central_gap_event(event, param);
    break;

  default:
    break;
  }
}

static const char *disc_reason_text(uint8_t reason)
{
  switch (reason)
  {
  case 0x08:
    return "connection timeout";
  case 0x13:
    return "peer closed the link";
  case 0x16:
    return "local closed the link";
  case 0x3E:
    return "link failed to establish";
  default:
    return "see HCI error code";
  }
}

static void handle_write(esp_ble_gatts_cb_param_t *param)
{
  uint16_t handle = param->write.handle;

  if (handle == s_handles16[IDX16_CHAR_RX_CFG] && param->write.len == 2)
  {
    s_notify_rx = (param->write.value[0] & 0x01) != 0;
    ESP_LOGI(TAG, "notify (%04x) %s", s_uuid_char, s_notify_rx ? "enabled" : "disabled");
    return;
  }

  if (handle == s_handles128[IDX128_CHAR_CFG] && param->write.len == 2)
  {
    s_notify_128 = (param->write.value[0] & 0x01) != 0;
    ESP_LOGI(TAG, "notify (128-bit) %s", s_notify_128 ? "enabled" : "disabled");
    return;
  }

  if (handle == s_handles16[IDX16_CHAR_RX_VAL] || handle == s_handles16[IDX16_CHAR_TX_VAL] ||
      handle == s_handles128[IDX128_CHAR_VAL])
  {
    ldg_at_ble_rx(param->write.value, param->write.len);
  }
}

/* 两张表都处理完 (成功或失败) 且 16 位服务已启动后, 才开始广播 */
static void try_finish_gatt(void)
{
  if (!s_tab16_done || !s_tab128_done || !s_svc16_started || s_service_started)
  {
    return;
  }

  s_service_started = true;
  apply_adv_config();
}

static void on_attr_tab_created(esp_ble_gatts_cb_param_t *param)
{
  bool is16 = param->add_attr_tab.svc_inst_id == LDG_TAB16;
  uint16_t expected = is16 ? IDX16_NB : IDX128_NB;
  const char *which = is16 ? "16-bit" : "128-bit";

  if (param->add_attr_tab.status != ESP_GATT_OK || param->add_attr_tab.num_handle != expected)
  {
    ESP_LOGE(TAG, "create %s service table failed, status=%d handles=%d",
             which, param->add_attr_tab.status, param->add_attr_tab.num_handle);
    if (is16)
    {
      s_tab16_done = true;
    }
    else
    {
      s_tab128_done = true;
    }
    try_finish_gatt();
    return;
  }

  if (is16)
  {
    memcpy(s_handles16, param->add_attr_tab.handles, sizeof(s_handles16));
    s_tab16_done = true;
    esp_ble_gatts_start_service(s_handles16[IDX16_SVC]);
  }
  else
  {
    memcpy(s_handles128, param->add_attr_tab.handles, sizeof(s_handles128));
    s_tab128_done = true;
    esp_ble_gatts_start_service(s_handles128[IDX128_SVC]);
  }
}

static void gatts_event_handler(esp_gatts_cb_event_t event, esp_gatt_if_t gatts_if,
                                esp_ble_gatts_cb_param_t *param)
{
  switch (event)
  {
  case ESP_GATTS_REG_EVT:
    if (param->reg.status != ESP_GATT_OK)
    {
      ESP_LOGE(TAG, "gatts register failed, status=%d", param->reg.status);
      break;
    }
    s_gatts_if = gatts_if;
    /* 一张表只能有一个 service, 两个服务分别建表 */
    if (esp_ble_gatts_create_attr_tab(s_db16, gatts_if, IDX16_NB, LDG_TAB16) != ESP_OK)
    {
      ESP_LOGE(TAG, "create 16-bit service table failed");
      s_tab16_done = true;
    }
    else
    {
      ESP_LOGI(TAG, "creating 16-bit service table (%d attrs)", IDX16_NB);
    }
    if (esp_ble_gatts_create_attr_tab(s_db128, gatts_if, IDX128_NB, LDG_TAB128) != ESP_OK)
    {
      ESP_LOGE(TAG, "create 128-bit service table failed");
      s_tab128_done = true;
    }
    else
    {
      ESP_LOGI(TAG, "creating 128-bit service table (%d attrs)", IDX128_NB);
    }
    try_finish_gatt();
    break;

  case ESP_GATTS_CREAT_ATTR_TAB_EVT:
    ESP_LOGI(TAG, "attr table created, inst=%u status=%d handles=%d",
             param->add_attr_tab.svc_inst_id, param->add_attr_tab.status,
             param->add_attr_tab.num_handle);
    on_attr_tab_created(param);
    break;

  case ESP_GATTS_START_EVT:
    ESP_LOGI(TAG, "service started, handle=%d", param->start.service_handle);
    if (s_tab16_done && param->start.service_handle == s_handles16[IDX16_SVC])
    {
      s_svc16_started = true;
    }
    try_finish_gatt();
    break;

  case ESP_GATTS_CONNECT_EVT:
    if (s_connected)
    {
      ESP_LOGW(TAG, "another connection rejected");
      esp_ble_gap_disconnect(param->connect.remote_bda);
      break;
    }
    ESP_LOGI(TAG, "central connected, conn_id=%d", param->connect.conn_id);
    s_connected = true;
    s_conn_id = param->connect.conn_id;
    s_gatts_if = gatts_if;
    memcpy(s_remote_bda, param->connect.remote_bda, sizeof(s_remote_bda));
    s_notify_rx = false;
    s_notify_128 = false;
    s_adv_on = false;
    s_mtu = 23;
    ESP_LOGI(TAG, "connected, conn_id=%d, peer=%02x%02x%02x%02x%02x%02x",
             s_conn_id,
             param->connect.remote_bda[0], param->connect.remote_bda[1],
             param->connect.remote_bda[2], param->connect.remote_bda[3],
             param->connect.remote_bda[4], param->connect.remote_bda[5]);
    ldg_at_log("+CONNECTED>>%02x%02x%02x%02x%02x%02x,0",
              s_remote_bda[0], s_remote_bda[1], s_remote_bda[2],
              s_remote_bda[3], s_remote_bda[4], s_remote_bda[5]);
    break;

  case ESP_GATTS_DISCONNECT_EVT:
    ESP_LOGI(TAG, "disconnected, reason=0x%x (%s)", param->disconnect.reason,
             disc_reason_text(param->disconnect.reason));
    s_connected = false;
    s_notify_rx = false;
    s_notify_128 = false;
    s_adv_on = false;
    ldg_at_log("+DISC:SUCCESS");
    /* 广播已停, 重新下发一次地址, 避免控制器丢失随机地址导致重连后广播启动失败 */
    reapply_rand_addr();
    apply_adv_config();
    break;

  case ESP_GATTS_WRITE_EVT:
    if (!param->write.is_prep)
    {
      ESP_LOGD(TAG, "write handle=0x%04x len=%u", param->write.handle, param->write.len);
      handle_write(param);
    }
    break;

  case ESP_GATTS_MTU_EVT:
    s_mtu = param->mtu.mtu;
    ESP_LOGI(TAG, "MTU=%d", s_mtu);
    break;

  case ESP_GATTS_READ_EVT:
  case ESP_GATTS_CONF_EVT:
  case ESP_GATTS_EXEC_WRITE_EVT:
  default:
    break;
  }
}

bool ldg_ble_init(void)
{
  if (g_ldg.btmode != 0 && g_ldg.btmode != 1 && g_ldg.btmode != 4)
  {
    ESP_LOGI(TAG, "BLE disabled by BTMODE=%u", g_ldg.btmode);
    return false;
  }

  s_uuid_svc = g_ldg.uuid_svc;
  s_uuid_char = g_ldg.uuid_char;
  s_uuid_write = g_ldg.uuid_write;
  uuid_to_le(g_ldg.uuid_svc128, s_uuid_svc128);
  uuid_to_le(g_ldg.uuid_trx128, s_uuid_trx128);
  build_attr_db();
  build_adv_data();

  s_tx_mutex = xSemaphoreCreateMutex();
  s_adv_timer = xTimerCreate("ldg_adv", pdMS_TO_TICKS(3000), pdTRUE, NULL, adv_watchdog_cb);

  /* 未配对设备断开时 Bluedroid 会刷大量清理日志, 对使用无意义, 只保留错误级别 */
  esp_log_level_set("BT_BTM", ESP_LOG_ERROR);
  esp_log_level_set("BT_HCI", ESP_LOG_ERROR);

  esp_err_t err = esp_ble_gatts_register_callback(gatts_event_handler);
  if (err == ESP_OK)
  {
    err = esp_ble_gap_register_callback(gap_event_handler);
  }
  if (err == ESP_OK)
  {
    /* 必须在 app_register 之前: 一旦开始广播就改不了地址 (BT_BTM: Advertising or scanning now) */
    set_rand_addr();
    s_own_addr_type = s_use_rand_addr ? BLE_ADDR_TYPE_RANDOM : BLE_ADDR_TYPE_PUBLIC;
    err = esp_ble_gatts_app_register(LDG_APP_ID);
  }
  if (err == ESP_OK)
  {
    err = esp_ble_gatt_set_local_mtu(LDG_LOCAL_MTU);
  }
  if (err != ESP_OK)
  {
    ESP_LOGE(TAG, "BLE init failed: %s", esp_err_to_name(err));
    return false;
  }

  esp_ble_gap_set_device_name(g_ldg.name_ble);
  s_ble_active = true;

  if (s_adv_timer != NULL)
  {
    xTimerStart(s_adv_timer, 0);
  }

  ESP_LOGI(TAG, "BLE service=0x%04x notify=0x%04x write=0x%04x, name=\"%s\"",
           s_uuid_svc, s_uuid_char, s_uuid_write, g_ldg.name_ble);
  return true;
}
