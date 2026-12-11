#include "ldg_internal.h"
#include "ldg_ble_central.h"

#include <stdio.h>
#include <string.h>

#include "esp_bt.h"
#include "esp_gap_ble_api.h"
#include "esp_gatt_common_api.h"
#include "esp_gattc_api.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "freertos/timers.h"

#define TAG "ldg_ble_c"

#define LDG_CENTRAL_APP_ID 0x56
#define LDG_SCAN_DURATION 10      /* 秒 */
#define LDG_SCAN_INTERVAL 0x60    /* 60 ms */
#define LDG_SCAN_WINDOW 0x30      /* 30 ms */
#define LDG_NOTIFY_TIMEOUT_MS 8000
#define LDG_CONNECT_TIMEOUT_MS 10000

static esp_gatt_if_t s_gattc_if = ESP_GATT_IF_NONE;
static uint16_t s_conn_id;
static esp_bd_addr_t s_remote_bda;
static uint8_t s_remote_addr_type = BLE_ADDR_TYPE_PUBLIC;

static bool s_connected;
static bool s_ready; /* 已找到服务和特征, 可以收发 */
static bool s_scanning;
static bool s_scan_params_set;
static bool s_open_pending;

/* 连接重试: 扫描缓存里没有该地址时, 类型只能猜;
 * 先用一种试, 失败后自动换另一种(公共 <-> 随机), 避免"连 30 秒没反应" */
static bool s_type_known;
static uint8_t s_type_try;   /* 0=已试公共, 1=已试随机 */
static bool s_retry_other_type;

/* 扫描期间发起连接是非法操作(控制器会拆链), 先停扫描再连 */
static bool s_connect_after_scan;
/* 扫描中再次 BLESCAN: 停止后自动重新开始 */
static bool s_scan_restart;

static uint16_t s_mtu = 23;
static uint16_t s_svc_start;
static uint16_t s_svc_end;
static bool s_svc_found;
static uint16_t s_write_handle;
static uint16_t s_noti_handle;
static uint8_t s_write_props;
static uint8_t s_noti_props;
static uint16_t s_cccd_handle;
static uint8_t s_cccd_value;
static bool s_cccd_pending;
static uint32_t s_rx_packets;
static uint32_t s_rx_bytes;

static SemaphoreHandle_t s_tx_mutex;
static TimerHandle_t s_ready_timer;
static TimerHandle_t s_connect_timer;
static TimerHandle_t s_scan_timer;

static uint8_t scan_db_addr_type(const uint8_t *bda);
static void do_open(uint8_t addr_type);

/* ---------- 工具 ---------- */

static bool is_connected_peer(const uint8_t *bda)
{
  return s_connected && memcmp(s_remote_bda, bda, 6) == 0;
}

static void uuid_from_config(uint8_t len, uint16_t u16, const uint8_t u128[16], esp_bt_uuid_t *out)
{
  memset(out, 0, sizeof(*out));
  if (len == 16)
  {
    out->len = ESP_UUID_LEN_128;
    /* 参数按大端输入, 协议栈要求小端 */
    for (int i = 0; i < 16; i++)
    {
      out->uuid.uuid128[i] = u128[15 - i];
    }
  }
  else
  {
    out->len = ESP_UUID_LEN_16;
    out->uuid.uuid16 = u16;
  }
}

static bool uuid_is(const esp_bt_uuid_t *a, const esp_bt_uuid_t *b)
{
  if (a->len != b->len)
  {
    return false;
  }
  if (a->len == ESP_UUID_LEN_16)
  {
    return a->uuid.uuid16 == b->uuid.uuid16;
  }
  if (a->len == ESP_UUID_LEN_128)
  {
    return memcmp(a->uuid.uuid128, b->uuid.uuid128, 16) == 0;
  }
  return false;
}

/* 把前 16 字节转成 "31 32 33" 这样的文本, 供 DEBUG 日志用 */
static const char *hex_preview(const uint8_t *data, size_t len)
{
  static char buf[3 * 16 + 2];
  size_t n = 0;
  for (size_t i = 0; i < len && i < 16 && n + 4 < sizeof(buf); i++)
  {
    n += (size_t)snprintf(buf + n, sizeof(buf) - n, "%02x ", data[i]);
  }
  buf[n] = 0;
  return buf;
}

/* 把 UUID 转成 FFE0 / 128 位 32 个 hex 的文本 (日志里看得懂) */static const char *uuid_text(const esp_bt_uuid_t *uuid)
{
  static char buf[40];
  if (uuid->len == ESP_UUID_LEN_16)
  {
    snprintf(buf, sizeof(buf), "0x%04X", uuid->uuid.uuid16);
  }
  else if (uuid->len == ESP_UUID_LEN_128)
  {
    /* 协议栈里是小端序, 打印时按人读的大端序反着输出 */
    for (int i = 0; i < 16; i++)
    {
      snprintf(buf + i * 2, 3, "%02X", uuid->uuid.uuid128[15 - i]);
    }
    buf[32] = 0;
  }
  else
  {
    snprintf(buf, sizeof(buf), "(len=%d)", uuid->len);
  }
  return buf;
}

/* ---------- 对外状态 ---------- */

bool ldg_ble_central_connected(void)
{
  return s_connected;
}

bool ldg_ble_central_ready(void)
{
  return s_connected && s_ready;
}

bool ldg_ble_central_scanning(void)
{
  return s_scanning;
}

bool ldg_ble_central_addr(uint8_t addr[6])
{
  if (!s_connected)
  {
    memset(addr, 0, 6);
    return false;
  }
  memcpy(addr, s_remote_bda, 6);
  return true;
}

/* ---------- 发送 ---------- */

bool ldg_ble_central_write(const uint8_t *data, size_t len)
{
  if (!s_ready || s_gattc_if == ESP_GATT_IF_NONE || data == NULL || len == 0)
  {
    return false;
  }

  size_t chunk = (s_mtu > 3) ? (size_t)(s_mtu - 3) : 20;
  if (chunk > 512)
  {
    chunk = 512;
  }

  /* 对端只声明了 Write(0x08) 时必须带响应: 无响应写会被对端按规范丢弃且不报错。
   * 带响应写一次只能有一笔在途, 所以重试间隔放长一点, 让上一笔先完成。 */
  esp_gatt_write_type_t write_type =
      (s_write_props & ESP_GATT_CHAR_PROP_BIT_WRITE_NR) ? ESP_GATT_WRITE_TYPE_NO_RSP
                                                        : ESP_GATT_WRITE_TYPE_RSP;
  TickType_t retry_delay =
      pdMS_TO_TICKS(write_type == ESP_GATT_WRITE_TYPE_RSP ? 30 : 10);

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
    for (int retry = 0; retry < 3 && !sent; retry++)
    {
      esp_err_t err = esp_ble_gattc_write_char(s_gattc_if, s_conn_id, s_write_handle,
                                               (uint16_t)send_len, (uint8_t *)(data + offset),
                                               write_type, ESP_GATT_AUTH_REQ_NONE);
      if (err == ESP_OK)
      {
        sent = true;
      }
      else
      {
        vTaskDelay(retry_delay);
      }
    }

    if (!sent)
    {
      ESP_LOGW(TAG, "write failed, drop %u bytes", (unsigned)send_len);
      if (s_tx_mutex != NULL)
      {
        xSemaphoreGive(s_tx_mutex);
      }
      return false;
    }
    offset += send_len;
  }

  if (s_tx_mutex != NULL)
  {
    xSemaphoreGive(s_tx_mutex);
  }
  return true;
}

/* ---------- 连接管理 ---------- */

static void reset_link_state(void)
{
  s_connected = false;
  s_ready = false;
  s_svc_found = false;
  s_svc_start = 0;
  s_svc_end = 0;
  s_write_handle = 0;
  s_noti_handle = 0;
  s_write_props = 0;
  s_noti_props = 0;
  s_mtu = 23;
}

/* 链路结束 (对端断开或本地关闭): 两个 GATTC 事件的收尾动作完全一样 */
static void link_down(void)
{
  reset_link_state();
  s_open_pending = false;
  if (s_ready_timer != NULL)
  {
    xTimerStop(s_ready_timer, 0);
  }
  if (s_connect_timer != NULL)
  {
    xTimerStop(s_connect_timer, 0);
  }
  ldg_ble_suspend_adv(false);
}

/* 真正的打开动作 (地址/类型已就绪) */
static void do_open(uint8_t addr_type)
{
  s_remote_addr_type = (addr_type == 1) ? BLE_ADDR_TYPE_RANDOM : BLE_ADDR_TYPE_PUBLIC;
  s_type_try = (addr_type == 1) ? 1 : 0;
  reset_link_state();
  s_open_pending = true;

  ESP_LOGI(TAG, "connecting %02x%02x%02x%02x%02x%02x (addr_type=%s%s)",
           s_remote_bda[0], s_remote_bda[1], s_remote_bda[2],
           s_remote_bda[3], s_remote_bda[4], s_remote_bda[5],
           s_remote_addr_type == BLE_ADDR_TYPE_RANDOM ? "random" : "public",
           s_type_known ? "" : ", type guessed");

  esp_err_t err = esp_ble_gattc_open(s_gattc_if, s_remote_bda, s_remote_addr_type, true);
  if (err != ESP_OK)
  {
    ESP_LOGE(TAG, "gattc open failed: %s", esp_err_to_name(err));
    s_open_pending = false;
    ldg_at_log("+BLECON:FAIL");
    return;
  }

  if (s_connect_timer != NULL)
  {
    xTimerStart(s_connect_timer, 0);
  }
}

/* 连接失败: 类型是猜的就换另一种再试一次 */
static void connect_failed(void)
{
  if (!s_type_known && s_retry_other_type)
  {
    s_retry_other_type = false;
    uint8_t other = (s_type_try == 0) ? 1 : 0;
    ESP_LOGW(TAG, "retry connect with addr_type=%s", other ? "random" : "public");
    do_open(other);
    return;
  }

  s_open_pending = false;
  ldg_ble_suspend_adv(false);
  ldg_at_log("+BLECON:FAIL");
}

static void ready_timeout_cb(TimerHandle_t timer)
{
  (void)timer;

  if (!s_connected || s_ready)
  {
    return;
  }

  ESP_LOGW(TAG, "service/characteristic not found, disconnect");
  ldg_at_log("+BLEREADY:FAIL");
  esp_ble_gattc_close(s_gattc_if, s_conn_id);
}

static void connect_timeout_cb(TimerHandle_t timer)
{
  (void)timer;

  if (!s_open_pending || s_connected)
  {
    return;
  }

  /* 地址类型不对时控制器会干等 ~30s。这里提前收尾并尝试另一种类型;
   * 注意不要清 s_open_pending: 控制器那边还在挂着, 清掉会让下一次 open 立刻失败 */
  ESP_LOGW(TAG, "connect timeout, abort and retry/cancel");
  esp_ble_gap_disconnect(s_remote_bda);
  connect_failed();
}

/* 订阅完成: 标记可透传并上报 */
static void central_mark_ready(void)
{
  if (s_ready)
  {
    return;
  }
  s_ready = true;
  if (s_ready_timer != NULL)
  {
    xTimerStop(s_ready_timer, 0);
  }
  ESP_LOGI(TAG, "ready, write=0x%04x notify=0x%04x (subscribed)", s_write_handle, s_noti_handle);
  ldg_at_log("+BLEREADY:OK");
  ldg_at_log("+BLECON=%02x%02x%02x%02x%02x%02x",
             s_remote_bda[0], s_remote_bda[1], s_remote_bda[2],
             s_remote_bda[3], s_remote_bda[4], s_remote_bda[5]);
}

static void start_search(void)
{
  esp_err_t err = esp_ble_gattc_search_service(s_gattc_if, s_conn_id, NULL);
  if (err != ESP_OK)
  {
    ESP_LOGE(TAG, "search service failed: %s", esp_err_to_name(err));
  }
}

static void find_characteristics(void)
{
  ESP_LOGI(TAG, "search done: service %s, handles 0x%04x-0x%04x",
           s_svc_found ? "found" : "NOT found", s_svc_start, s_svc_end);

  if (!s_svc_found)
  {
    ESP_LOGW(TAG, "service not found on peer");
    ldg_at_log("+BLEREADY:FAIL");
    esp_ble_gattc_close(s_gattc_if, s_conn_id);
    return;
  }

  esp_bt_uuid_t write_uuid;
  esp_bt_uuid_t noti_uuid;
  uuid_from_config(g_ldg.uuid_c_write_len, g_ldg.uuid_c_write, g_ldg.uuid_c_write128, &write_uuid);
  uuid_from_config(g_ldg.uuid_c_noti_len, g_ldg.uuid_c_noti, g_ldg.uuid_c_noti128, &noti_uuid);

  esp_gattc_char_elem_t elem;
  uint16_t count = 1;

  s_write_handle = 0;
  s_noti_handle = 0;
  s_write_props = 0;
  s_noti_props = 0;

  if (esp_ble_gattc_get_char_by_uuid(s_gattc_if, s_conn_id, s_svc_start, s_svc_end,
                                     write_uuid, &elem, &count) == ESP_GATT_OK &&
      count > 0)
  {
    s_write_handle = elem.char_handle;
    s_write_props = elem.properties;
    ESP_LOGI(TAG, "write char  %s handle=0x%04x props=0x%02x",
             uuid_text(&write_uuid), s_write_handle, (unsigned)elem.properties);
  }
  else
  {
    ESP_LOGW(TAG, "write char  %s NOT found in 0x%04x-0x%04x",
             uuid_text(&write_uuid), s_svc_start, s_svc_end);
  }

  count = 1;
  if (esp_ble_gattc_get_char_by_uuid(s_gattc_if, s_conn_id, s_svc_start, s_svc_end,
                                     noti_uuid, &elem, &count) == ESP_GATT_OK &&
      count > 0)
  {
    s_noti_handle = elem.char_handle;
    s_noti_props = elem.properties;
    ESP_LOGI(TAG, "notify char %s handle=0x%04x props=0x%02x%s%s",
             uuid_text(&noti_uuid), s_noti_handle, (unsigned)elem.properties,
             (elem.properties & ESP_GATT_CHAR_PROP_BIT_NOTIFY) ? " notify" : "",
             (elem.properties & ESP_GATT_CHAR_PROP_BIT_INDICATE) ? " indicate" : "");
  }
  else
  {
    ESP_LOGW(TAG, "notify char %s NOT found in 0x%04x-0x%04x",
             uuid_text(&noti_uuid), s_svc_start, s_svc_end);
  }

  /* JDY 类模块常用同一个特征既写又通知: 缺一个就用另一个补上, 避免白连一次 */
  if (s_write_handle == 0 && s_noti_handle != 0)
  {
    s_write_handle = s_noti_handle;
    s_write_props = s_noti_props;
    ESP_LOGW(TAG, "no write characteristic, reuse notify handle 0x%04x", s_write_handle);
  }
  else if (s_noti_handle == 0 && s_write_handle != 0)
  {
    s_noti_handle = s_write_handle;
    s_noti_props = s_write_props;
    ESP_LOGW(TAG, "no notify characteristic, reuse write handle 0x%04x", s_noti_handle);
  }

  if (s_write_handle == 0 || s_noti_handle == 0)
  {
    ESP_LOGW(TAG, "characteristics missing (write=%u notify=%u)",
             s_write_handle, s_noti_handle);
    ldg_at_log("+BLEREADY:FAIL");
    esp_ble_gattc_close(s_gattc_if, s_conn_id);
    return;
  }

  char wbuf[40];
  char nbuf[40];
  snprintf(wbuf, sizeof(wbuf), "%s", uuid_text(&write_uuid));
  snprintf(nbuf, sizeof(nbuf), "%s", uuid_text(&noti_uuid));
  ESP_LOGI(TAG, "characteristics: write %s handle=0x%04x, notify %s handle=0x%04x, subscribing",
           wbuf, s_write_handle, nbuf, s_noti_handle);

  /* 关键: esp_ble_gattc_register_for_notify() 只在本地登记(BTA 表), 不会写对端 CCCD。
   * 不自己写 CCCD(0x2902), 从机就永远不发通知 —— 这就是"能发不能收"的根因。 */
  if (esp_ble_gattc_register_for_notify(s_gattc_if, s_remote_bda, s_noti_handle) != ESP_OK)
  {
    ESP_LOGE(TAG, "register for notify failed");
    ldg_at_log("+BLEREADY:FAIL");
    esp_ble_gattc_close(s_gattc_if, s_conn_id);
    return;
  }

  uint8_t cccd_value = (s_noti_props & ESP_GATT_CHAR_PROP_BIT_NOTIFY) ? 0x01 : 0x02;
  if ((s_noti_props & (ESP_GATT_CHAR_PROP_BIT_NOTIFY | ESP_GATT_CHAR_PROP_BIT_INDICATE)) == 0)
  {
    ESP_LOGW(TAG, "notify char has neither notify nor indicate property (props=0x%02x)",
             (unsigned)s_noti_props);
  }

  esp_bt_uuid_t cccd_uuid = {
      .len = ESP_UUID_LEN_16,
      .uuid = {.uuid16 = ESP_GATT_UUID_CHAR_CLIENT_CONFIG},
  };
  esp_gattc_descr_elem_t descr;
  uint16_t dcount = 1;
  esp_gatt_status_t st = esp_ble_gattc_get_descr_by_char_handle(
      s_gattc_if, s_conn_id, s_noti_handle, cccd_uuid, &descr, &dcount);

  if (st != ESP_GATT_OK || dcount == 0)
  {
    ESP_LOGW(TAG, "CCCD (0x2902) not found for handle 0x%04x, notifications may not work",
             s_noti_handle);
    central_mark_ready();
    return;
  }

  s_cccd_handle = descr.handle;
  s_cccd_value = cccd_value;
  s_cccd_pending = true;

  uint8_t value[2] = {cccd_value, 0x00};
  esp_err_t err = esp_ble_gattc_write_char_descr(s_gattc_if, s_conn_id, descr.handle,
                                                sizeof(value), value,
                                                ESP_GATT_WRITE_TYPE_RSP, ESP_GATT_AUTH_REQ_NONE);
  if (err != ESP_OK)
  {
    ESP_LOGE(TAG, "CCCD write failed: %s", esp_err_to_name(err));
    s_cccd_pending = false;
    central_mark_ready();
    return;
  }

  ESP_LOGI(TAG, "writing CCCD 0x%04x = 0x%04x (%s) for notify char 0x%04x",
           descr.handle, cccd_value,
           cccd_value == 0x01 ? "notify" : "indicate", s_noti_handle);
}

bool ldg_ble_central_connect(const uint8_t addr[6], uint8_t addr_type)
{
  if (s_gattc_if == ESP_GATT_IF_NONE)
  {
    ESP_LOGW(TAG, "connect refused: GATT client not ready");
    return false;
  }
  if (s_connected || s_open_pending || ldg_ble_connected())
  {
    ESP_LOGW(TAG, "connect refused: connected=%d opening=%d peripheral_up=%d",
             s_connected, s_open_pending, ldg_ble_connected());
    return false;
  }

  memcpy(s_remote_bda, addr, 6);

  /* 类型由调用方决定(AT+BLECON 未写类型时它已经查过扫描缓存), 这里只用缓存判断"要不要换一种重试" */
  s_type_known = scan_db_addr_type(addr) != 0xFF;
  s_retry_other_type = !s_type_known;
  s_type_try = (addr_type == 1) ? 1 : 0;

  /* 扫描过程中发起连接控制器不接受, 先停扫描, 等 STOP 事件里再连 */
  if (s_scanning)
  {
    ESP_LOGI(TAG, "stop scan before connect");
    s_connect_after_scan = true;
    esp_ble_gap_stop_scanning();
    return true;
  }

  do_open(addr_type);
  return s_open_pending;
}

void ldg_ble_central_disconnect(void)
{
  if (s_connected)
  {
    esp_ble_gattc_close(s_gattc_if, s_conn_id);
    return;
  }
  if (s_open_pending)
  {
    esp_ble_gap_disconnect(s_remote_bda);
    s_open_pending = false;
    ldg_ble_suspend_adv(false);
  }
}

bool ldg_ble_central_read(void)
{
  if (!s_ready)
  {
    return false;
  }

  uint16_t handle = s_noti_handle ? s_noti_handle : s_write_handle;
  if (handle == 0)
  {
    return false;
  }

  ESP_LOGI(TAG, "read request, handle=0x%04x", handle);
  return esp_ble_gattc_read_char(s_gattc_if, s_conn_id, handle, ESP_GATT_AUTH_REQ_NONE) == ESP_OK;
}

/* ---------- 扫描 ---------- */

/* 扫描结果按地址去重: 同一台设备只报一次 (名字后补到时再补一行) */
#define LDG_SCAN_MAX_DEVS 32

typedef struct
{
  uint8_t bda[6];
  uint8_t addr_type;
  bool named;
} ldg_scan_dev_t;

static ldg_scan_dev_t s_scan_devs[LDG_SCAN_MAX_DEVS];
static uint8_t s_scan_dev_count;

static void scan_db_reset(void)
{
  s_scan_dev_count = 0;
  memset(s_scan_devs, 0, sizeof(s_scan_devs));
}

/**
 * @return 0 首次出现(已记录), 1 已存在但这次能补名字, -1 忽略
 */
static int scan_db_update(const uint8_t *bda, uint8_t addr_type, bool has_name)
{
  for (uint8_t i = 0; i < s_scan_dev_count; i++)
  {
    if (memcmp(s_scan_devs[i].bda, bda, 6) == 0)
    {
      if (!s_scan_devs[i].named && has_name)
      {
        s_scan_devs[i].named = true;
        return 1;
      }
      return -1;
    }
  }

  if (s_scan_dev_count < LDG_SCAN_MAX_DEVS)
  {
    memcpy(s_scan_devs[s_scan_dev_count].bda, bda, 6);
    s_scan_devs[s_scan_dev_count].addr_type = addr_type;
    s_scan_devs[s_scan_dev_count].named = has_name;
    s_scan_dev_count++;
  }
  return 0;
}

/** 查扫描缓存里的地址类型; 找不到时返回 0xFF */
static uint8_t scan_db_addr_type(const uint8_t *bda)
{
  for (uint8_t i = 0; i < s_scan_dev_count; i++)
  {
    if (memcmp(s_scan_devs[i].bda, bda, 6) == 0)
    {
      return s_scan_devs[i].addr_type;
    }
  }
  return 0xFF;
}

uint8_t ldg_ble_central_addr_type_for(const uint8_t addr[6])
{
  return scan_db_addr_type(addr);
}

uint32_t ldg_ble_central_rx_packets(void)
{
  return s_rx_packets;
}

uint32_t ldg_ble_central_rx_bytes(void)
{
  return s_rx_bytes;
}

static void scan_result_log(esp_ble_gap_cb_param_t *param)
{
  if (param->scan_rst.search_evt != ESP_GAP_SEARCH_INQ_RES_EVT)
  {
    return;
  }

  /* 广播包 + 扫描响应里找完整/短名称 */
  uint8_t total = (uint8_t)(param->scan_rst.adv_data_len + param->scan_rst.scan_rsp_len);
  uint8_t name_len = 0;
  char name[33] = "";
  uint8_t *p = esp_ble_resolve_adv_data_by_type(param->scan_rst.ble_adv, total,
                                                ESP_BLE_AD_TYPE_NAME_CMPL, &name_len);
  if (p == NULL || name_len == 0)
  {
    p = esp_ble_resolve_adv_data_by_type(param->scan_rst.ble_adv, total,
                                         ESP_BLE_AD_TYPE_NAME_SHORT, &name_len);
  }
  if (p != NULL && name_len > 0)
  {
    if (name_len > sizeof(name) - 1)
    {
      name_len = sizeof(name) - 1;
    }
    memcpy(name, p, name_len);
    name[name_len] = 0;
  }

  const uint8_t *bda = param->scan_rst.bda;
  uint8_t addr_type = (uint8_t)param->scan_rst.ble_addr_type;

  if (scan_db_update(bda, addr_type, name[0] != 0) < 0)
  {
    return;
  }

  ESP_LOGI(TAG, "found %02x%02x%02x%02x%02x%02x type=%u rssi=%d name=\"%s\"",
           bda[0], bda[1], bda[2], bda[3], bda[4], bda[5],
           (unsigned)addr_type, param->scan_rst.rssi, name);

  ldg_at_log("+BLEDEV=%02x%02x%02x%02x%02x%02x,%u,%d,%s",
            bda[0], bda[1], bda[2], bda[3], bda[4], bda[5],
            (unsigned)addr_type, param->scan_rst.rssi, name);
}

void ldg_ble_central_scan_start(void)
{
  if (s_scanning || s_connected || s_open_pending || s_gattc_if == ESP_GATT_IF_NONE)
  {
    ESP_LOGW(TAG, "scan ignored: scanning=%d connected=%d opening=%d if=%d",
             s_scanning, s_connected, s_open_pending, s_gattc_if);
    return;
  }

  ESP_LOGI(TAG, "scan start (%u s)", (unsigned)LDG_SCAN_DURATION);
  s_scanning = true;
  scan_db_reset();

  if (s_scan_timer != NULL)
  {
    xTimerStart(s_scan_timer, 0);
  }

  if (s_scan_params_set)
  {
    if (esp_ble_gap_start_scanning(LDG_SCAN_DURATION) != ESP_OK)
    {
      ESP_LOGE(TAG, "start scanning failed");
      s_scanning = false;
      if (s_scan_timer != NULL)
      {
        xTimerStop(s_scan_timer, 0);
      }
    }
    return;
  }

  esp_ble_scan_params_t params = {
      .scan_type = BLE_SCAN_TYPE_ACTIVE,
      .own_addr_type = BLE_ADDR_TYPE_PUBLIC,
      .scan_filter_policy = BLE_SCAN_FILTER_ALLOW_ALL,
      .scan_interval = LDG_SCAN_INTERVAL,
      .scan_window = LDG_SCAN_WINDOW,
      .scan_duplicate = BLE_SCAN_DUPLICATE_DISABLE,
  };

  esp_err_t err = esp_ble_gap_set_scan_params(&params);
  if (err != ESP_OK)
  {
    ESP_LOGE(TAG, "set scan params failed: %s", esp_err_to_name(err));
    s_scanning = false;
    if (s_scan_timer != NULL)
    {
      xTimerStop(s_scan_timer, 0);
    }
  }
}

void ldg_ble_central_scan_stop(void)
{
  if (s_scanning)
  {
    s_scan_restart = false;
    esp_ble_gap_stop_scanning();
  }
}

/* 已经开始扫描: 先停掉, STOP 事件里重新开始 (对 BLESCAN 重复下发更友好) */
void ldg_ble_central_scan_restart(void)
{
  if (s_scanning)
  {
    ESP_LOGI(TAG, "restart scan");
    s_scan_restart = true;
    esp_ble_gap_stop_scanning();
    return;
  }
  ldg_ble_central_scan_start();
}

/* 扫描结束收尾: 定时到期(INQ_CMPL)和主动停止(SCAN_STOP_COMPLETE)共用 */
static void finish_scan(void)
{
  if (s_scan_timer != NULL)
  {
    xTimerStop(s_scan_timer, 0);
  }
  if (s_scanning)
  {
    s_scanning = false;
    ldg_at_log("+BLESCANEND");
  }
  if (s_connect_after_scan)
  {
    s_connect_after_scan = false;
    do_open(s_type_try);
  }
  else if (s_scan_restart)
  {
    s_scan_restart = false;
    ldg_ble_central_scan_start();
  }
}

/* 扫描看门狗: 正常情况下控制器会在 duration 后自己停;
 * 万一完成/停止事件都没来(参数被拒/控制器异常), 这里强制清状态, 否则之后 BLESCAN 永远 BUSY */
static void scan_watchdog_cb(TimerHandle_t timer)
{
  (void)timer;

  if (!s_scanning)
  {
    return;
  }

  ESP_LOGW(TAG, "scan watchdog: no stop event in %u s, force reset",
           (unsigned)(LDG_SCAN_DURATION + 10));
  s_scanning = false;
  s_connect_after_scan = false;
  s_scan_restart = false;
  esp_ble_gap_stop_scanning();
  ldg_at_log("+BLESCANEND");
}

/* ---------- 事件 ---------- */

void ldg_ble_central_gap_event(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param)
{
  switch (event)
  {
  case ESP_GAP_BLE_SCAN_PARAM_SET_COMPLETE_EVT:
    ESP_LOGI(TAG, "scan params set, status=%d", param->scan_param_cmpl.status);
    if (param->scan_param_cmpl.status == ESP_BT_STATUS_SUCCESS)
    {
      s_scan_params_set = true;
      if (s_scanning && esp_ble_gap_start_scanning(LDG_SCAN_DURATION) != ESP_OK)
      {
        ESP_LOGE(TAG, "start scanning failed");
        finish_scan();
      }
    }
    else
    {
      ESP_LOGE(TAG, "scan params rejected, status=%d", param->scan_param_cmpl.status);
      finish_scan();
    }
    break;

  case ESP_GAP_BLE_SCAN_START_COMPLETE_EVT:
    if (param->scan_start_cmpl.status != ESP_BT_STATUS_SUCCESS)
    {
      ESP_LOGE(TAG, "scan start failed, status=%d", param->scan_start_cmpl.status);
      finish_scan();
    }
    break;

  case ESP_GAP_BLE_SCAN_RESULT_EVT:
    if (param->scan_rst.search_evt == ESP_GAP_SEARCH_INQ_CMPL_EVT)
    {
      ESP_LOGI(TAG, "scan complete, devices=%u", (unsigned)s_scan_dev_count);
      finish_scan();
    }
    else if (s_scanning)
    {
      scan_result_log(param);
    }
    break;

  case ESP_GAP_BLE_SCAN_STOP_COMPLETE_EVT:
    ESP_LOGI(TAG, "scan stop, status=%d, devices=%u",
             param->scan_stop_cmpl.status, (unsigned)s_scan_dev_count);
    finish_scan();
    break;
  default:
    break;
  }
}

static void gattc_cb(esp_gattc_cb_event_t event, esp_gatt_if_t gattc_if,
                     esp_ble_gattc_cb_param_t *param)
{
  switch (event)
  {
  case ESP_GATTC_REG_EVT:
    if (param->reg.status == ESP_GATT_OK)
    {
      s_gattc_if = gattc_if;
      ESP_LOGI(TAG, "GATT client registered, if=%d", gattc_if);
    }
    else
    {
      ESP_LOGE(TAG, "GATT client register failed, status=%d", param->reg.status);
    }
    break;

  case ESP_GATTC_CONNECT_EVT:
    s_conn_id = param->connect.conn_id;
    memcpy(s_remote_bda, param->connect.remote_bda, sizeof(s_remote_bda));
    s_mtu = 23;
    /* 主动连出去时先关广播, 避免同时被连造成两条 BLE 链路 */
    ldg_ble_suspend_adv(true);
    ESP_LOGI(TAG, "link up, conn_id=%d, peer=%02x%02x%02x%02x%02x%02x",
             s_conn_id,
             s_remote_bda[0], s_remote_bda[1], s_remote_bda[2],
             s_remote_bda[3], s_remote_bda[4], s_remote_bda[5]);
    break;

  case ESP_GATTC_OPEN_EVT:
    s_open_pending = false;
    if (s_connect_timer != NULL)
    {
      xTimerStop(s_connect_timer, 0);
    }
    if (param->open.status == ESP_GATT_OK)
    {
      s_connected = true;
      s_conn_id = param->open.conn_id;
      s_mtu = param->open.mtu > 0 ? param->open.mtu : 23;
      ESP_LOGI(TAG, "open ok, mtu=%u, searching services", s_mtu);
      esp_ble_gattc_send_mtu_req(s_gattc_if, s_conn_id);
      ESP_LOGI(TAG, "service discovery start");
      start_search();
      if (s_ready_timer != NULL)
      {
        xTimerStart(s_ready_timer, 0);
      }
    }
    else
    {
      ESP_LOGE(TAG, "open failed, status=%d", param->open.status);
      /* 类型猜错时换一种再试; 否则收尾恢复广播 */
      connect_failed();
    }
    break;

  case ESP_GATTC_CFG_MTU_EVT:
    if (param->cfg_mtu.status == ESP_GATT_OK && param->cfg_mtu.mtu > 0)
    {
      s_mtu = param->cfg_mtu.mtu;
    }
    break;

  case ESP_GATTC_SEARCH_RES_EVT:
    if (param->search_res.conn_id == s_conn_id && param->search_res.is_primary)
    {
      esp_bt_uuid_t want;
      uuid_from_config(g_ldg.uuid_c_svc_len, g_ldg.uuid_c_svc, g_ldg.uuid_c_svc128, &want);

      ESP_LOGI(TAG, "service found: %s handles 0x%04x-0x%04x%s",
               uuid_text(&param->search_res.srvc_id.uuid),
               param->search_res.start_handle, param->search_res.end_handle,
               uuid_is(&param->search_res.srvc_id.uuid, &want) ? "   <= target" : "");

      if (uuid_is(&param->search_res.srvc_id.uuid, &want))
      {
        s_svc_found = true;
        s_svc_start = param->search_res.start_handle;
        s_svc_end = param->search_res.end_handle;
      }
    }
    break;

  case ESP_GATTC_SEARCH_CMPL_EVT:
    if (param->search_cmpl.conn_id == s_conn_id)
    {
      ESP_LOGI(TAG, "service discovery complete, status=%d", param->search_cmpl.status);
      find_characteristics();
    }
    break;

  case ESP_GATTC_REG_FOR_NOTIFY_EVT:
    /* 注意: 这个事件只说明"本地已登记", 不代表对端 CCCD 已打开;
     * 真正生效要等我们写 CCCD 的 ESP_GATTC_WRITE_DESCR_EVT */
    ESP_LOGI(TAG, "notify registered locally, handle=0x%04x status=%d",
             param->reg_for_notify.handle, param->reg_for_notify.status);
    if (param->reg_for_notify.status != ESP_GATT_OK)
    {
      ESP_LOGE(TAG, "register for notify failed, status=%d", param->reg_for_notify.status);
    }
    break;

  case ESP_GATTC_WRITE_DESCR_EVT:
    ESP_LOGI(TAG, "descriptor write, handle=0x%04x status=%d",
             param->write.handle, param->write.status);
    if (s_cccd_pending && param->write.handle == s_cccd_handle)
    {
      s_cccd_pending = false;
      if (param->write.status == ESP_GATT_OK)
      {
        ESP_LOGI(TAG, "notify enabled: CCCD 0x%04x = 0x%04x on char 0x%04x",
                 s_cccd_handle, s_cccd_value, s_noti_handle);
      }
      else
      {
        ESP_LOGE(TAG, "CCCD write rejected, status=%d (peer won't notify)",
                 param->write.status);
      }
      /* 无论成败都标记 ready: 至少 write 方向和 read 可用, 通知是否有数据由 AT+BLESTAT 判断 */
      central_mark_ready();
    }
    break;

  case ESP_GATTC_NOTIFY_EVT:
    /* 只按连接过滤, 不卡具体句柄: 对端的通知句柄可能和本地缓存里的 char_handle 不完全一致 */
    if (param->notify.conn_id == s_conn_id &&
        param->notify.value != NULL && param->notify.value_len > 0)
    {
      ESP_LOGI(TAG, "notify handle=0x%04x len=%u (subscribed=0x%04x)",
               param->notify.handle, param->notify.value_len, s_noti_handle);
      ESP_LOGD(TAG, "notify data: %s", hex_preview(param->notify.value, param->notify.value_len));
      s_rx_packets++;
      s_rx_bytes += param->notify.value_len;
      ldg_at_ble_central_rx(param->notify.value, param->notify.value_len);
    }
    else
    {
      ESP_LOGW(TAG, "notify dropped: conn_id=%d (mine=%d) handle=0x%04x len=%u",
               param->notify.conn_id, s_conn_id, param->notify.handle,
               param->notify.value_len);
    }
    break;

  case ESP_GATTC_READ_CHAR_EVT:
    ESP_LOGI(TAG, "read char handle=0x%04x status=%d len=%u",
             param->read.handle, param->read.status, param->read.value_len);
    if (param->read.status == ESP_GATT_OK && param->read.value != NULL && param->read.value_len > 0)
    {
      ESP_LOGD(TAG, "read data: %s", hex_preview(param->read.value, param->read.value_len));
      ldg_at_ble_central_rx(param->read.value, param->read.value_len);
    }
    break;

  case ESP_GATTC_WRITE_CHAR_EVT:
    if (param->write.status != ESP_GATT_OK)
    {
      ESP_LOGW(TAG, "write char failed, status=%d", param->write.status);
    }
    break;

  case ESP_GATTC_DISCONNECT_EVT:
    if (is_connected_peer(param->disconnect.remote_bda))
    {
      ESP_LOGI(TAG, "disconnected, reason=0x%x", param->disconnect.reason);
      ldg_at_log("+BLEDISC:SUCCESS");
    }
    link_down();
    break;

  case ESP_GATTC_CLOSE_EVT:
    link_down();
    break;

  default:
    break;
  }
}

void ldg_ble_central_init(void)
{
  /* BTMODE 2/3 关闭 BLE */
  if (g_ldg.btmode == 2 || g_ldg.btmode == 3)
  {
    ESP_LOGI(TAG, "BLE central disabled by BTMODE=%u", g_ldg.btmode);
    return;
  }

  s_tx_mutex = xSemaphoreCreateMutex();
  s_ready_timer = xTimerCreate("ldg_blecmp", pdMS_TO_TICKS(LDG_NOTIFY_TIMEOUT_MS), pdFALSE, NULL,
                               ready_timeout_cb);
  s_connect_timer = xTimerCreate("ldg_blecnt", pdMS_TO_TICKS(LDG_CONNECT_TIMEOUT_MS), pdFALSE, NULL,
                                 connect_timeout_cb);
  s_scan_timer = xTimerCreate("ldg_blescn", pdMS_TO_TICKS((LDG_SCAN_DURATION + 10) * 1000), pdFALSE,
                              NULL, scan_watchdog_cb);

  esp_err_t err = esp_ble_gattc_register_callback(gattc_cb);
  if (err == ESP_OK)
  {
    err = esp_ble_gattc_app_register(LDG_CENTRAL_APP_ID);
  }
  if (err != ESP_OK)
  {
    ESP_LOGE(TAG, "BLE central init failed: %s", esp_err_to_name(err));
    return;
  }

  ESP_LOGI(TAG, "BLE central ready (service=0x%04x write=0x%04x notify=0x%04x)",
           g_ldg.uuid_c_svc, g_ldg.uuid_c_write, g_ldg.uuid_c_noti);
}
