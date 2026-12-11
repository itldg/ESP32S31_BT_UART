#include "ldg_internal.h"

#include <stdio.h>
#include <string.h>

#include "esp_bt.h"
#include "esp_bt_device.h"
#include "esp_bt_main.h"
#include "esp_gap_bt_api.h"
#include "esp_log.h"
#include "esp_spp_api.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#define TAG "ldg_spp"

#define LDG_SPP_SLOTS 7
#define LDG_SPP_FALLBACK_SCN 1
#define LDG_INQ_DURATION 8 /* 单位 1.28 s, 约 10 秒 */

typedef struct
{
  bool online;
  uint32_t handle;
  uint8_t bda[6];
} ldg_spp_link_t;

static ldg_spp_link_t s_links[LDG_SPP_SLOTS];
static bool s_srv_started;
static bool s_inquiry;
static bool s_connect_pending;
static uint8_t s_pending_bda[6];
static uint8_t s_auth_retry;

static void inq_dev_reset(void);

static bool classic_enabled(void)
{
  return g_ldg.btmode != 4;
}

static int slot_of_handle(uint32_t handle)
{
  for (int i = 0; i < LDG_SPP_SLOTS; i++)
  {
    if (s_links[i].online && s_links[i].handle == handle)
    {
      return i;
    }
  }
  return -1;
}

static int slot_of_bda(const uint8_t *bda)
{
  for (int i = 0; i < LDG_SPP_SLOTS; i++)
  {
    if (s_links[i].online && memcmp(s_links[i].bda, bda, 6) == 0)
    {
      return i;
    }
  }
  return -1;
}

static int free_slot(void)
{
  for (int i = 0; i < LDG_SPP_SLOTS; i++)
  {
    if (!s_links[i].online)
    {
      return i;
    }
  }
  return -1;
}

static int online_count(void)
{
  int n = 0;
  for (int i = 0; i < LDG_SPP_SLOTS; i++)
  {
    if (s_links[i].online)
    {
      n++;
    }
  }
  return n;
}

/* BTMODE 1/3 是单连接(与 JDY-34S 一致), 0/2 才是多连 */
static int max_links(void)
{
  return (g_ldg.btmode == 1 || g_ldg.btmode == 3) ? 1 : LDG_SPP_SLOTS;
}

static size_t frame_size(void)
{
  return g_ldg.mtu ? 120 : 500;
}

bool ldg_spp_connected(void)
{
  for (int i = 0; i < LDG_SPP_SLOTS; i++)
  {
    if (s_links[i].online)
    {
      return true;
    }
  }
  return false;
}

bool ldg_spp_slot_online(uint8_t slot)
{
  if (slot < 1 || slot > LDG_SPP_SLOTS)
  {
    return false;
  }
  return s_links[slot - 1].online;
}

bool ldg_spp_slot_addr(uint8_t slot, uint8_t bda[6])
{
  if (slot < 1 || slot > LDG_SPP_SLOTS)
  {
    return false;
  }
  memcpy(bda, s_links[slot - 1].bda, 6);
  return s_links[slot - 1].online;
}

void ldg_spp_disconnect_slot(uint8_t slot)
{
  if (slot < 1 || slot > LDG_SPP_SLOTS)
  {
    return;
  }
  if (s_links[slot - 1].online)
  {
    esp_spp_disconnect(s_links[slot - 1].handle);
  }
}

void ldg_spp_disconnect_all(void)
{
  for (int i = 0; i < LDG_SPP_SLOTS; i++)
  {
    if (s_links[i].online)
    {
      esp_spp_disconnect(s_links[i].handle);
    }
  }
}

bool ldg_spp_write_slot(uint8_t slot, const uint8_t *data, size_t len)
{
  if (data == NULL || len == 0 || slot < 1 || slot > LDG_SPP_SLOTS)
  {
    return false;
  }
  if (!s_links[slot - 1].online)
  {
    return false;
  }

  uint32_t handle = s_links[slot - 1].handle;
  size_t chunk = frame_size();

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
      if (esp_spp_write(handle, (int)send_len, (uint8_t *)(data + offset)) == ESP_OK)
      {
        sent = true;
      }
      else
      {
        vTaskDelay(pdMS_TO_TICKS(10));
      }
    }
    if (!sent)
    {
      ESP_LOGW(TAG, "slot %u write failed, drop %u bytes", slot, (unsigned)send_len);
      return false;
    }
    offset += send_len;
  }
  return true;
}

void ldg_spp_write_all(const uint8_t *data, size_t len)
{
  for (uint8_t slot = 1; slot <= LDG_SPP_SLOTS; slot++)
  {
    if (s_links[slot - 1].online)
    {
      ldg_spp_write_slot(slot, data, len);
    }
  }
}

void ldg_spp_refresh_name(void)
{
  if (!classic_enabled())
  {
    return;
  }
  esp_bt_gap_set_device_name(g_ldg.name_spp);
}

void ldg_spp_inquiry_start(void)
{
  if (!classic_enabled() || s_inquiry)
  {
    return;
  }
  inq_dev_reset();
  if (esp_bt_gap_start_discovery(ESP_BT_INQ_MODE_GENERAL_INQUIRY, LDG_INQ_DURATION, 0) == ESP_OK)
  {
    s_inquiry = true;
  }
}

void ldg_spp_inquiry_stop(void)
{
  if (s_inquiry)
  {
    esp_bt_gap_cancel_discovery();
  }
}

/* 启动一次 SDP + 连接 (不碰配对信息) */
static void spp_start_connect(void)
{
  if (esp_spp_start_discovery(s_pending_bda) != ESP_OK)
  {
    /* 拿不到 SDP 通道就用 SPP 默认通道 1 */
    esp_spp_connect(ESP_SPP_SEC_NONE, ESP_SPP_ROLE_MASTER, LDG_SPP_FALLBACK_SCN, s_pending_bda);
  }
}

static const char *auth_status_text(uint8_t stat)
{
  switch (stat)
  {
  case ESP_BT_STATUS_SUCCESS:
    return "success";
  case ESP_BT_STATUS_TIMEOUT:
    return "timeout";
  case ESP_BT_STATUS_FAIL:
    return "fail";
  case ESP_BT_STATUS_NOT_READY:
    return "not ready";
  case ESP_BT_STATUS_AUTH_FAILURE:
    return "auth failure";
  case ESP_BT_STATUS_AUTH_REJECTED:
    return "auth rejected";
  case ESP_BT_STATUS_INVALID_STATIC_RAND_ADDR:
    return "invalid rand addr";
  case ESP_BT_STATUS_PEER_LE_DATA_LEN_UNSUPPORTED:
    return "peer le data len unsupported";
  case ESP_BT_STATUS_CONTROL_LE_DATA_LEN_UNSUPPORTED:
    return "ctrl le data len unsupported";
  default:
    return "see esp_bt_status_t";
  }
}

void ldg_spp_connect_addr(const uint8_t bda[6])
{
  if (!classic_enabled())
  {
    ESP_LOGW(TAG, "SPP connect ignored: classic BT disabled by BTMODE=%u", g_ldg.btmode);
    return;
  }

  ESP_LOGI(TAG, "CONA %02x%02x%02x%02x%02x%02x: start SDP (keep existing bond)",
           bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);

  memcpy(s_pending_bda, bda, 6);
  s_connect_pending = true;
  s_auth_retry = 1;

  /* 这里**不删** link key: 只删自己的一份而对方还留着旧 key, 对端仍用旧 key
   * 加密、我们没有 → 每次连接都 Authentication fail reason 5。
   * 只有真失败时才在重试里清一次。 */
  spp_start_connect();
}

void ldg_spp_del_bond(const uint8_t bda[6])
{
  esp_err_t err = esp_bt_gap_remove_bond_device((uint8_t *)bda);
  ESP_LOGI(TAG, "remove bond %02x%02x%02x%02x%02x%02x: %s",
           bda[0], bda[1], bda[2], bda[3], bda[4], bda[5], esp_err_to_name(err));
}

/* 鉴权失败后最多自动重试一次: 先清掉本机 link key 再连, 让双方重新配对 */
void ldg_spp_retry_pending(void)
{
  if (!s_connect_pending || s_auth_retry == 0)
  {
    return;
  }
  s_auth_retry--;
  ESP_LOGW(TAG, "authentication failed, remove bond and retry");
  esp_bt_gap_remove_bond_device((uint8_t *)s_pending_bda);
  spp_start_connect();
}

static void link_add(uint32_t handle, const uint8_t *bda)
{
  int idx = slot_of_handle(handle);
  if (idx < 0)
  {
    if (online_count() >= max_links())
    {
      ESP_LOGW(TAG, "BTMODE=%u allows %d link, reject extra peer", g_ldg.btmode, max_links());
      esp_spp_disconnect(handle);
      return;
    }
    idx = free_slot();
  }
  if (idx < 0)
  {
    ESP_LOGW(TAG, "no free connection slot, reject");
    esp_spp_disconnect(handle);
    return;
  }

  s_links[idx].online = true;
  s_links[idx].handle = handle;
  memcpy(s_links[idx].bda, bda, 6);

  ESP_LOGI(TAG, "connected, slot=%d, peer=%02x%02x%02x%02x%02x%02x",
           idx + 1, bda[0], bda[1], bda[2], bda[3], bda[4], bda[5]);
  ldg_at_log("+CONNECTED>>0x%02x%02x%02x%02x%02x%02x,%d",
            bda[0], bda[1], bda[2], bda[3], bda[4], bda[5], idx + 1);
}

static void link_remove(uint32_t handle)
{
  int idx = slot_of_handle(handle);
  if (idx < 0)
  {
    return;
  }
  ESP_LOGI(TAG, "disconnected, slot=%d", idx + 1);
  s_links[idx].online = false;
  s_links[idx].handle = 0;
  memset(s_links[idx].bda, 0, sizeof(s_links[idx].bda));
  ldg_at_log("+DISC:SUCCESS");
}

static void spp_connect_pending(uint8_t scn)
{
  if (!s_connect_pending)
  {
    return;
  }
  s_connect_pending = false;
  if (scn == 0)
  {
    scn = LDG_SPP_FALLBACK_SCN;
  }
  ESP_LOGI(TAG, "SDP done: scn=%u, connecting", scn);
  esp_spp_connect(ESP_SPP_SEC_NONE, ESP_SPP_ROLE_MASTER, scn, s_pending_bda);
}

static void spp_cb(esp_spp_cb_event_t event, esp_spp_cb_param_t *param)
{
  switch (event)
  {
  case ESP_SPP_INIT_EVT:
    ESP_LOGI(TAG, "SPP init, status=%d", param->init.status);
    if (param->init.status == ESP_SPP_SUCCESS)
    {
      esp_spp_start_srv(ESP_SPP_SEC_NONE, ESP_SPP_ROLE_SLAVE, 0, g_ldg.name_spp);
    }
    else
    {
      ESP_LOGE(TAG, "SPP init failed, status=%d", param->init.status);
    }
    break;

  case ESP_SPP_START_EVT:
    if (param->start.status == ESP_SPP_SUCCESS)
    {
      s_srv_started = true;
      esp_bt_gap_set_scan_mode(ESP_BT_CONNECTABLE, ESP_BT_GENERAL_DISCOVERABLE);
      ESP_LOGI(TAG, "SPP server started, scn=%d, name=\"%s\"", param->start.scn, g_ldg.name_spp);
    }
    else
    {
      ESP_LOGE(TAG, "SPP server start failed, status=%d", param->start.status);
    }
    break;

  case ESP_SPP_SRV_STOP_EVT:
    s_srv_started = false;
    break;

  case ESP_SPP_SRV_OPEN_EVT:
    ESP_LOGI(TAG, "server port open, status=%d, handle=%u", param->srv_open.status,
             (unsigned)param->srv_open.handle);
    if (param->srv_open.status == ESP_SPP_SUCCESS)
    {
      link_add(param->srv_open.handle, param->srv_open.rem_bda);
    }
    break;

  case ESP_SPP_OPEN_EVT:
    ESP_LOGI(TAG, "client port open, status=%d, handle=%u", param->open.status,
             (unsigned)param->open.handle);
    if (param->open.status == ESP_SPP_SUCCESS)
    {
      link_add(param->open.handle, param->open.rem_bda);
    }
    break;

  case ESP_SPP_CLOSE_EVT:
    link_remove(param->close.handle);
    break;

  case ESP_SPP_DISCOVERY_COMP_EVT:
    ESP_LOGI(TAG, "SDP result, status=%d, scn_num=%u", param->disc_comp.status,
             param->disc_comp.scn_num);
    spp_connect_pending(param->disc_comp.status == ESP_SPP_SUCCESS && param->disc_comp.scn_num > 0
                            ? param->disc_comp.scn[0]
                            : 0);
    break;

  case ESP_SPP_DATA_IND_EVT: {
    int idx = slot_of_handle(param->data_ind.handle);
    if (idx >= 0)
    {
      ESP_LOGD(TAG, "rx %u bytes on slot %d", param->data_ind.len, idx + 1);
      ldg_at_spp_rx((uint8_t)(idx + 1), param->data_ind.data, param->data_ind.len);
    }
    break;
  }

  case ESP_SPP_CL_INIT_EVT:
    ESP_LOGI(TAG, "client init, status=%d, sec_id=%u", param->cl_init.status,
             param->cl_init.sec_id);
    break;

  case ESP_SPP_CONG_EVT:
    if (param->cong.cong)
    {
      ESP_LOGW(TAG, "congested, handle=%u", (unsigned)param->cong.handle);
    }
    break;

  case ESP_SPP_WRITE_EVT:
    if (param->write.status != ESP_SPP_SUCCESS)
    {
      ESP_LOGW(TAG, "write failed, status=%d", param->write.status);
    }
    break;

  default:
    break;
  }
}

/* 经典蓝牙搜索会把同一台设备报很多次(每次先报地址再补名字), 这里按地址去重:
 * 第一次出现就输出一行; 之后只有"补上名字"时才再输出一次 */
#define LDG_INQ_MAX_DEVS 32

typedef struct
{
  uint8_t bda[6];
  bool named;
} ldg_inq_dev_t;

static ldg_inq_dev_t s_inq_devs[LDG_INQ_MAX_DEVS];
static uint8_t s_inq_dev_count;

static void inq_dev_reset(void)
{
  s_inq_dev_count = 0;
  memset(s_inq_devs, 0, sizeof(s_inq_devs));
}

/**
 * @return 0 未见过(已记录), 1 见过但这次能补名字, -1 忽略
 */
static int inq_dev_update(const uint8_t *bda, bool has_name)
{
  for (uint8_t i = 0; i < s_inq_dev_count; i++)
  {
    if (memcmp(s_inq_devs[i].bda, bda, 6) == 0)
    {
      if (!s_inq_devs[i].named && has_name)
      {
        s_inq_devs[i].named = true;
        return 1;
      }
      return -1;
    }
  }

  if (s_inq_dev_count < LDG_INQ_MAX_DEVS)
  {
    memcpy(s_inq_devs[s_inq_dev_count].bda, bda, 6);
    s_inq_devs[s_inq_dev_count].named = has_name;
    s_inq_dev_count++;
  }
  return 0;
}

static void log_remote_device(const uint8_t *bda, int num_prop, esp_bt_gap_dev_prop_t *prop)
{
  char name[64] = "";
  int rssi = 0;

  for (int i = 0; i < num_prop; i++)
  {
    if (prop[i].type == ESP_BT_GAP_DEV_PROP_BDNAME && prop[i].val != NULL)
    {
      size_t len = (size_t)prop[i].len;
      if (len > sizeof(name) - 1)
      {
        len = sizeof(name) - 1;
      }
      memcpy(name, prop[i].val, len);
      name[len] = 0;
    }
    else if (prop[i].type == ESP_BT_GAP_DEV_PROP_RSSI && prop[i].val != NULL)
    {
      rssi = *(int8_t *)prop[i].val;
    }
    else if (prop[i].type == ESP_BT_GAP_DEV_PROP_EIR && name[0] == 0 && prop[i].val != NULL)
    {
      const uint8_t *eir = (const uint8_t *)prop[i].val;
      int left = prop[i].len;
      while (left > 1)
      {
        uint8_t len = eir[0];
        if (len == 0 || len + 1 > left)
        {
          break;
        }
        if (eir[1] == 0x09 || eir[1] == 0x08)
        {
          size_t copy = len - 1;
          if (copy > sizeof(name) - 1)
          {
            copy = sizeof(name) - 1;
          }
          memcpy(name, eir + 2, copy);
          name[copy] = 0;
          break;
        }
        eir += len + 1;
        left -= len + 1;
      }
    }
  }

  if (inq_dev_update(bda, name[0] != 0) < 0)
  {
    return;
  }

  ldg_at_log("+DEV=0x%02x%02x%02x%02x%02x%02x,%d,%s",
            bda[0], bda[1], bda[2], bda[3], bda[4], bda[5], rssi, name);
}

static void pin_reply(const uint8_t *bda)
{
  char digits[8];
  int len = snprintf(digits, sizeof(digits), "%04lu", (unsigned long)g_ldg.pin);
  esp_bt_pin_code_t code = {0};

  if (len < 0)
  {
    return;
  }
  if (len > (int)sizeof(code))
  {
    len = (int)sizeof(code);
  }
  memcpy(code, digits, (size_t)len);
  esp_bt_gap_pin_reply((uint8_t *)bda, true, (uint8_t)len, code);
}

static void gap_bt_cb(esp_bt_gap_cb_event_t event, esp_bt_gap_cb_param_t *param)
{
  switch (event)
  {
  case ESP_BT_GAP_DISC_RES_EVT:
    log_remote_device(param->disc_res.bda, param->disc_res.num_prop, param->disc_res.prop);
    break;

  case ESP_BT_GAP_DISC_STATE_CHANGED_EVT:
    if (param->disc_st_chg.state == ESP_BT_GAP_DISCOVERY_STOPPED)
    {
      if (s_inquiry)
      {
        s_inquiry = false;
        ldg_at_log("+SINQ");
      }
      inq_dev_reset();
    }
    break;

  case ESP_BT_GAP_PIN_REQ_EVT:
    ESP_LOGI(TAG, "legacy pin request%s", param->pin_req.min_16_digit ? " (16 digits)" : "");
    pin_reply(param->pin_req.bda);
    break;

  case ESP_BT_GAP_CFM_REQ_EVT:
    ESP_LOGI(TAG, "ssp confirm request, number=%06lu", (unsigned long)param->cfm_req.num_val);
    esp_bt_gap_ssp_confirm_reply(param->cfm_req.bda, true);
    break;

  case ESP_BT_GAP_KEY_NOTIF_EVT:
    ESP_LOGI(TAG, "ssp passkey=%06lu", (unsigned long)param->key_notif.passkey);
    break;

  case ESP_BT_GAP_AUTH_CMPL_EVT:
    if (param->auth_cmpl.stat == ESP_BT_STATUS_SUCCESS)
    {
      ESP_LOGI(TAG, "authentication success, peer name=\"%s\"", param->auth_cmpl.device_name);
    }
    else
    {
      ESP_LOGE(TAG, "authentication failed, status=%d (%s)",
               param->auth_cmpl.stat, auth_status_text(param->auth_cmpl.stat));
      ldg_spp_retry_pending();
    }
    break;

  case ESP_BT_GAP_MODE_CHG_EVT:
    ESP_LOGI(TAG, "mode changed, mode=%d", param->mode_chg.mode);
    break;

  default:
    break;
  }
}

#define LDG_AUTOCONN_GAP_MS 4000  /* 两个目标之间至少隔这么久 */
#define LDG_AUTOCONN_WAIT_MS 15000 /* 单个目标最多等这么久 */

static void autoconnect_task(void *arg)
{
  (void)arg;
  vTaskDelay(pdMS_TO_TICKS(1500));

  for (uint8_t i = 0; i < g_ldg.band_count; i++)
  {
    if (slot_of_bda(g_ldg.band[i]) >= 0)
    {
      continue;
    }

    ldg_spp_connect_addr(g_ldg.band[i]);

    /* 一次只连一个: SDP 没结束就发下一个, s_pending_bda 会被覆盖,
     * 迟到的 SDP 结果就会用前一台的通道去连后一台地址 */
    uint32_t waited = 0;
    while (waited < LDG_AUTOCONN_WAIT_MS)
    {
      vTaskDelay(pdMS_TO_TICKS(100));
      waited += 100;
      if (slot_of_bda(g_ldg.band[i]) >= 0)
      {
        break;
      }
      if (!s_connect_pending && waited >= LDG_AUTOCONN_GAP_MS)
      {
        break;
      }
    }
  }
  vTaskDelete(NULL);
}

void ldg_spp_init(void)
{
  if (!classic_enabled())
  {
    ESP_LOGI(TAG, "Classic BT disabled by BTMODE=%u", g_ldg.btmode);
    return;
  }

  esp_err_t err = esp_bt_gap_register_callback(gap_bt_cb);
  if (err == ESP_OK)
  {
    err = esp_spp_register_callback(spp_cb);
  }
  if (err == ESP_OK)
  {
    esp_spp_cfg_t cfg = {
        .mode = ESP_SPP_MODE_CB,
        .enable_l2cap_ertm = true,
        .tx_buffer_size = 0,
    };
    err = esp_spp_enhanced_init(&cfg);
  }
  if (err != ESP_OK)
  {
    ESP_LOGE(TAG, "SPP init failed: %s", esp_err_to_name(err));
    return;
  }

  esp_bt_gap_set_device_name(g_ldg.name_spp);

  /* SSP 用 DisplayYesNo + 自动确认: 对端(JDY 类模块)会发起数字比较,
   * 若用 NoInputNoOutput(Just Works) 会被要求 MITM 的对端拒绝, 表现为
   * Authentication fail reason 5。数字比较由 CFM_REQ 里自动应答。 */
  esp_bt_io_cap_t iocap = ESP_BT_IO_CAP_IO;
  esp_bt_gap_set_security_param(ESP_BT_SP_IOCAP_MODE, &iocap, sizeof(uint8_t));

  esp_bt_pin_type_t pin_type = ESP_BT_PIN_TYPE_VARIABLE;
  esp_bt_pin_code_t pin_code = {0};
  esp_bt_gap_set_pin(pin_type, 0, pin_code);

  if (g_ldg.band_count > 0 && g_ldg.btmode != 0 && g_ldg.btmode != 4)
  {
    xTaskCreate(autoconnect_task, "ldg_spp_conn", 4096, NULL, 5, NULL);
  }

  ESP_LOGI(TAG, "classic BT ready, name=\"%s\", band=%u", g_ldg.name_spp, g_ldg.band_count);
}
