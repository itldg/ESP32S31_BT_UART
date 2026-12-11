#include "ldg_internal.h"

#include <ctype.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "driver/gpio.h"
#include "esp_err.h"
#include "esp_log.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs_flash.h"
#include "sdkconfig.h"

#define TAG "ldg_at"

#define LDG_AT_LINE_MAX 320

/* BOOT 键: 按下(低电平)时把收到的数据当 AT 指令, 松开则按透传
 * 用法与 JDY-34S 的 PWRC 引脚一致, 配成 -1 可关闭该功能 */
#ifndef CONFIG_LDG_BT_AT_KEY_GPIO
#define CONFIG_LDG_BT_AT_KEY_GPIO 61
#endif

#define LDG_AT_KEY_PRESSED_LEVEL 0

typedef struct
{
  char buf[LDG_AT_LINE_MAX];
  size_t len;
} ldg_line_t;

static ldg_line_t s_lines[LDG_CH_NUM];
static SemaphoreHandle_t s_cmd_mutex;
static uint8_t s_reply_slot;
static bool s_restart_pending;
static bool s_at_key_ready;

/**
 * BOOT 键是否按住 —— 按住时收到的数据强制按 AT 指令解析,
 * 这样已连接(默认透传)状态下也能发 AT+DISC 断开。
 */
static bool at_key_pressed(void)
{
  if (!s_at_key_ready)
  {
    return false;
  }
  return gpio_get_level(CONFIG_LDG_BT_AT_KEY_GPIO) == LDG_AT_KEY_PRESSED_LEVEL;
}
/** BOOT 键当前电平, 供 AT+KEY 诊断 (未启用时返回 -1) */
int ldg_at_key_level(void)
{
  if (!s_at_key_ready)
  {
    return -1;
  }
  return gpio_get_level(CONFIG_LDG_BT_AT_KEY_GPIO);
}

/** 未连接, 或按住 BOOT 键 → 按 AT 处理; 否则透传 */
static bool at_mode(void)
{
  return !ldg_link_connected() || at_key_pressed();
}

static const char *ch_name(ldg_channel_t ch)
{
  switch (ch)
  {
  case LDG_CH_UART:
    return "UART";
  case LDG_CH_BLE:
    return "BLE";
  case LDG_CH_SPP:
    return "SPP";
  case LDG_CH_BLE_M:
    return "BLE-M";
  default:
    return "?";
  }
}

/* ---------- 回包 ---------- */

static void reply_raw(ldg_channel_t ch, const char *data, size_t len)
{
  if (len == 0)
  {
    return;
  }

  /* 回包内容转成一行打出来, 方便对照 AT 指令排查 */
  char trace[192];
  size_t n = 0;
  for (size_t i = 0; i < len && n + 4 < sizeof(trace); i++)
  {
    char c = data[i];
    if (c == '\r')
    {
      trace[n++] = '\\';
      trace[n++] = 'r';
    }
    else if (c == '\n')
    {
      trace[n++] = '\\';
      trace[n++] = 'n';
    }
    else if (c >= 0x20 && c < 0x7F)
    {
      trace[n++] = c;
    }
    else
    {
      n += (size_t)snprintf(trace + n, sizeof(trace) - n, "\\x%02x", (unsigned char)c);
    }
  }
  trace[n] = 0;
  ESP_LOGD(TAG, "-> [%s] %s", ch_name(ch), trace);

  if (ch == LDG_CH_UART)
  {
    ldg_uart_write((const uint8_t *)data, len);
  }
  else if (ch == LDG_CH_BLE)
  {
    ldg_ble_notify((const uint8_t *)data, len);
  }
  else if (ch == LDG_CH_BLE_M)
  {
    ldg_ble_central_write((const uint8_t *)data, len);
  }
  else
  {
    ldg_spp_write_slot(s_reply_slot, (const uint8_t *)data, len);
  }
}

static void replyf(ldg_channel_t ch, const char *fmt, ...)
{
  char buf[384];
  va_list ap;
  va_start(ap, fmt);
  int len = vsnprintf(buf, sizeof(buf), fmt, ap);
  va_end(ap);
  if (len <= 0)
  {
    return;
  }
  if ((size_t)len >= sizeof(buf))
  {
    len = sizeof(buf) - 1;
  }
  reply_raw(ch, buf, (size_t)len);
}

static void reply_ok(ldg_channel_t ch)
{
  reply_raw(ch, "+OK\r\n", 5);
}

static void reply_err(ldg_channel_t ch, const char *code)
{
  replyf(ch, "+ERR=%s\r\n", code);
}

void ldg_at_log(const char *fmt, ...)
{
  if (!g_ldg.enlog)
  {
    return;
  }

  char buf[128];
  va_list ap;
  va_start(ap, fmt);
  int len = vsnprintf(buf, sizeof(buf) - 2, fmt, ap);
  va_end(ap);
  if (len <= 0)
  {
    return;
  }
  if ((size_t)len > sizeof(buf) - 3)
  {
    len = sizeof(buf) - 3;
  }
  buf[len++] = '\r';
  buf[len++] = '\n';
  /* 状态行走暂存区: 扫描结果连续出现时合成一段发出, 串口工具就不会拆得七零八落 */
  ldg_uart_write_staged((const uint8_t *)buf, (size_t)len);
}

/* ---------- 解析辅助 ---------- */

static const char *skip_spaces(const char *s)
{
  while (*s == ' ' || *s == '\t')
  {
    s++;
  }
  return s;
}

static bool parse_uint(const char *s, int base, uint32_t *out)
{
  if (s == NULL || *s == 0 || *s == '-')
  {
    return false;
  }

  char *end = NULL;
  unsigned long value = strtoul(s, &end, base);
  if (end == s || *end != 0 || value > 0xFFFFFFFFUL)
  {
    return false;
  }

  *out = (uint32_t)value;
  return true;
}

static int hex_nibble(char c)
{
  if (c >= '0' && c <= '9')
    return c - '0';
  if (c >= 'a' && c <= 'f')
    return c - 'a' + 10;
  if (c >= 'A' && c <= 'F')
    return c - 'A' + 10;
  return -1;
}

/** 定长十六进制字符串转字节, 长度必须正好是 len*2, 允许 "0x" 前缀 (与 +DEV 输出一致) */
static bool parse_hex_exact(const char *s, uint8_t *out, size_t len)
{
  if (s[0] == '0' && (s[1] == 'x' || s[1] == 'X'))
  {
    s += 2;
  }
  if (strlen(s) != len * 2)
  {
    return false;
  }
  for (size_t i = 0; i < len; i++)
  {
    int hi = hex_nibble(s[i * 2]);
    int lo = hex_nibble(s[i * 2 + 1]);
    if (hi < 0 || lo < 0)
    {
      return false;
    }
    out[i] = (uint8_t)((hi << 4) | lo);
  }
  return true;
}

static void mac_to_str(const uint8_t mac[6], char out[13])
{
  snprintf(out, 13, "%02x%02x%02x%02x%02x%02x",
           mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
}

static void reply_mac(ldg_channel_t ch, const char *key, const uint8_t mac[6])
{
  char str[13];
  mac_to_str(mac, str);
  replyf(ch, "+%s=%s\r\n", key, str);
}

static bool name_len_ok(const char *name, size_t min_len)
{
  size_t len = strlen(name);
  return len >= min_len && len <= LDG_NAME_MAX;
}

static void restart_task(void *arg)
{
  vTaskDelay(pdMS_TO_TICKS((uint32_t)(uintptr_t)arg));
  esp_restart();
}

static void schedule_restart(uint32_t delay_ms)
{
  if (s_restart_pending)
  {
    return;
  }
  s_restart_pending = true;
  if (xTaskCreate(restart_task, "ldg_restart", 2048, (void *)(uintptr_t)delay_ms, 5, NULL) != pdPASS)
  {
    s_restart_pending = false;
  }
}

/**
 * 查询/设置 0..max 的数值型参数
 * 查询只回一行 +KEY=value, 设置回 +OK, 与 JDY-34S 一致
 */
static bool u8_param(ldg_channel_t ch, const char *param, bool has_param,
                     uint8_t *field, uint32_t max, const char *key)
{
  if (!has_param)
  {
    replyf(ch, "+%s=%u\r\n", key, *field);
    return true;
  }

  uint32_t value = 0;
  if (!parse_uint(param, 10, &value) || value > max)
  {
    reply_err(ch, "PARAM");
    return false;
  }

  *field = (uint8_t)value;
  ldg_config_save();
  reply_ok(ch);
  return true;
}

static int band_find(const uint8_t bda[6])
{
  for (uint8_t i = 0; i < g_ldg.band_count; i++)
  {
    if (memcmp(g_ldg.band[i], bda, 6) == 0)
    {
      return (int)i;
    }
  }
  return -1;
}

static bool band_add(const uint8_t bda[6])
{
  if (band_find(bda) >= 0)
  {
    return true;
  }
  if (g_ldg.band_count >= LDG_BAND_MAX)
  {
    return false;
  }
  memcpy(g_ldg.band[g_ldg.band_count], bda, 6);
  g_ldg.band_count++;
  return true;
}

static void band_remove(const uint8_t bda[6])
{
  int idx = band_find(bda);
  if (idx < 0)
  {
    return;
  }
  for (uint8_t i = (uint8_t)idx; i + 1 < g_ldg.band_count; i++)
  {
    memcpy(g_ldg.band[i], g_ldg.band[i + 1], 6);
  }
  g_ldg.band_count--;
}

/* ---------- 主机侧 UUID (连接 BLE 从机时匹配的远端口 UUID) ---------- */

typedef struct
{
  uint8_t *len;
  uint16_t *value16;
  uint8_t *value128;
} ldg_cuuid_t;

static bool cuuid_target(const char *cmd, ldg_cuuid_t *out)
{
  if (!strncmp(cmd, "CSRV", 4))
  {
    out->len = &g_ldg.uuid_c_svc_len;
    out->value16 = &g_ldg.uuid_c_svc;
    out->value128 = g_ldg.uuid_c_svc128;
    return true;
  }
  if (!strncmp(cmd, "CWRITE", 6))
  {
    out->len = &g_ldg.uuid_c_write_len;
    out->value16 = &g_ldg.uuid_c_write;
    out->value128 = g_ldg.uuid_c_write128;
    return true;
  }
  if (!strncmp(cmd, "CNOTI", 5))
  {
    out->len = &g_ldg.uuid_c_noti_len;
    out->value16 = &g_ldg.uuid_c_noti;
    out->value128 = g_ldg.uuid_c_noti128;
    return true;
  }
  return false;
}

static void reply_cuuid(ldg_channel_t ch, const char *cmd, const ldg_cuuid_t *field)
{
  if (*field->len == 16)
  {
    char buf[40];
    for (int i = 0; i < 16; i++)
    {
      snprintf(buf + i * 2, 3, "%02X", field->value128[i]);
    }
    replyf(ch, "+%s=%s\r\n", cmd, buf);
    return;
  }
  replyf(ch, "+%s=%04X\r\n", cmd, *field->value16);
}

static bool cuuid_set(ldg_channel_t ch, const char *cmd, const char *param, const ldg_cuuid_t *field)
{
  bool want128 = strstr(cmd, "128") != NULL;

  if (want128)
  {
    uint8_t buf[16];
    if (strlen(param) != 32)
    {
      reply_err(ch, "LEN");
      return true;
    }
    if (!parse_hex_exact(param, buf, sizeof(buf)))
    {
      reply_err(ch, "PARAM");
      return true;
    }
    /* 三项都是 16 位时 128 位值不参与重复判断, 直接生效 */
    memcpy(field->value128, buf, sizeof(buf));
    *field->len = 16;
    ldg_config_save();
    reply_ok(ch);
    return true;
  }

  uint8_t raw[2];
  if (!parse_hex_exact(param, raw, sizeof(raw)))
  {
    reply_err(ch, strlen(param) != 4 ? "LEN" : "PARAM");
    return true;
  }
  uint16_t uuid = (uint16_t)((raw[0] << 8) | raw[1]);
  if (uuid == 0)
  {
    reply_err(ch, "PARAM");
    return true;
  }

  /* 三项都设为 16 位时必须互不相同, 否则收不到通知 */
  uint16_t svc = g_ldg.uuid_c_svc;
  uint16_t write = g_ldg.uuid_c_write;
  uint16_t noti = g_ldg.uuid_c_noti;
  if (field->value16 == &g_ldg.uuid_c_svc)
  {
    svc = uuid;
  }
  else if (field->value16 == &g_ldg.uuid_c_write)
  {
    write = uuid;
  }
  else
  {
    noti = uuid;
  }
  if (svc == write || svc == noti || write == noti)
  {
    reply_err(ch, "PARAM");
    return true;
  }

  *field->value16 = uuid;
  *field->len = 2;
  ldg_config_save();
  reply_ok(ch);
  return true;
}

/* ---------- 运行时日志级别 (AT+LOG) ---------- */
static uint8_t s_log_level = 3; /* 3=INFO, 与 ESP_LOG_INFO 值一致 */

static const char *const s_our_tags[] = {
    "ldg_at", "ldg_bt", "ldg_cfg", "ldg_uart", "ldg_ble", "ldg_ble_c", "ldg_spp",
};

/* 协议栈/控制器内部标签: 平时压到 ERROR, AT+LOG4 才放开
 * OLC = 控制器 page scan (src/olc_pscan.c), 建立经典蓝牙连接时会打
 * "pscan rxbuflink consumed" 之类的 W 级内部提示, 属正常现象 */
static const char *const s_bt_tags[] = {
    "BT_BTM", "BT_HCI", "BT_APPL", "BT_RFCOMM", "BT_BTC", "BT_L2CAP", "BT_SDP", "BT_GATTC",
    "OLC", "OLM_LMP", "OLM", "HCI",
};

static void apply_log_level(uint8_t level)
{
  esp_log_level_t lv = (esp_log_level_t)level;
  for (size_t i = 0; i < sizeof(s_our_tags) / sizeof(s_our_tags[0]); i++)
  {
    esp_log_level_set(s_our_tags[i], lv);
  }

  /* 协议栈日志平时压到 ERROR; 只有 DEBUG(4) 才放出来, 排查配对/发现流程时很有用 */
  esp_log_level_t bt_lv = (level >= 4) ? ESP_LOG_DEBUG : ESP_LOG_ERROR;
  for (size_t i = 0; i < sizeof(s_bt_tags) / sizeof(s_bt_tags[0]); i++)
  {
    esp_log_level_set(s_bt_tags[i], bt_lv);
  }

  s_log_level = level;
}

static void reply_help(ldg_channel_t ch)
{
  replyf(ch, "+HELP=LDG SPP+BLE UART v%s\r\n", LDG_BT_VERSION);
  replyf(ch, "+HELP=BTMODE=%u,SPP=\"%s\",BLE=\"%s\"\r\n",
         g_ldg.btmode, g_ldg.name_spp, g_ldg.name_ble);
  replyf(ch, "+HELP=UART=%c/8%c1,MTU=%u,ENLOG=%u,BATT=%u,LOG=%u\r\n",
         ldg_baud_to_char(g_ldg.baud),
         g_ldg.parity == 0 ? 'N' : (g_ldg.parity == 1 ? 'O' : 'E'),
         g_ldg.mtu, g_ldg.enlog, g_ldg.batt, s_log_level);
  replyf(ch, "+HELP=UUID=0x%04X,0x%04X,0x%04X,BAND=%u\r\n",
         g_ldg.uuid_svc, g_ldg.uuid_char, g_ldg.uuid_write, g_ldg.band_count);
  replyf(ch, "+HELP=CLIENT=SVR%u,WRITE%u,NOTI%u,BLESTAT=%u\r\n",
         g_ldg.uuid_c_svc_len == 16 ? 128 : g_ldg.uuid_c_svc,
         g_ldg.uuid_c_write_len == 16 ? 128 : g_ldg.uuid_c_write,
         g_ldg.uuid_c_noti_len == 16 ? 128 : g_ldg.uuid_c_noti,
         ldg_ble_central_ready() ? 1 : 0);
  reply_ok(ch);
}

/* ---------- 指令 ---------- */

static bool dispatch(const char *cmd, const char *param, bool has_param, ldg_channel_t ch)
{
  uint32_t value = 0;

  if (!strcmp(cmd, "BTMODE"))
  {
    if (!has_param)
    {
      replyf(ch, "+BTMODE=%u\r\n", g_ldg.btmode);
      return true;
    }
    if (!parse_uint(param, 10, &value) || value > 4)
    {
      reply_err(ch, "PARAM");
      return true;
    }
    g_ldg.btmode = (uint8_t)value;
    ldg_config_save();
    reply_ok(ch);
    return true;
  }

  if (!strcmp(cmd, "VERSION"))
  {
    if (has_param)
    {
      reply_err(ch, "PARAM");
      return true;
    }
    replyf(ch, "+LDG-BT-V%s\r\n", LDG_BT_VERSION);
    return true;
  }

  if (!strcmp(cmd, "RESET"))
  {
    if (has_param)
    {
      reply_err(ch, "PARAM");
      return true;
    }
    reply_ok(ch);
    schedule_restart(300);
    return true;
  }

  if (!strcmp(cmd, "DEFAULT"))
  {
    if (has_param)
    {
      reply_err(ch, "PARAM");
      return true;
    }
    /* 先回 +OK: nvs_flash_erase() 可能要几百毫秒 */
    reply_ok(ch);
    nvs_flash_erase();
    schedule_restart(300);
    return true;
  }

  if (!strcmp(cmd, "ENLOG"))
  {
    u8_param(ch, param, has_param, &g_ldg.enlog, 1, "ENLOG");
    return true;
  }

  if (!strcmp(cmd, "BAUD"))
  {
    if (!has_param)
    {
      replyf(ch, "+BAUD=%c\r\n", ldg_baud_to_char(g_ldg.baud));
      return true;
    }

    uint8_t idx = 0;
    if (strlen(param) == 1 && isxdigit((unsigned char)param[0]))
    {
      idx = (uint8_t)hex_nibble(param[0]);
    }
    else if (strlen(param) == 1 && toupper((unsigned char)param[0]) == 'G')
    {
      idx = 16;
    }

    if (idx < 1)
    {
      reply_err(ch, "PARAM");
      return true;
    }

    g_ldg.baud = idx;
    ldg_config_save();
    reply_ok(ch);
    ldg_uart_apply_config();
    return true;
  }

  if (!strcmp(cmd, "PARITY"))
  {
    if (u8_param(ch, param, has_param, &g_ldg.parity, 2, "PARITY") && has_param)
    {
      ldg_uart_apply_config();
    }
    return true;
  }

  if (!strcmp(cmd, "PIN"))
  {
    if (!has_param)
    {
      if (g_ldg.pin >= 100000)
      {
        replyf(ch, "+PIN=%06lu\r\n", (unsigned long)g_ldg.pin);
      }
      else
      {
        replyf(ch, "+PIN=%04lu\r\n", (unsigned long)g_ldg.pin);
      }
      return true;
    }

    size_t len = strlen(param);
    if (len != 4 && len != 6)
    {
      reply_err(ch, "LEN");
      return true;
    }
    for (size_t i = 0; i < len; i++)
    {
      if (!isdigit((unsigned char)param[i]))
      {
        reply_err(ch, "PARAM");
        return true;
      }
    }
    g_ldg.pin = (uint32_t)strtoul(param, NULL, 10);
    ldg_config_save();
    reply_ok(ch);
    return true;
  }

  if (!strcmp(cmd, "TYPE"))
  {
    u8_param(ch, param, has_param, &g_ldg.type, 1, "TYPE");
    return true;
  }

  if (!strcmp(cmd, "NAMB"))
  {
    if (!has_param)
    {
      replyf(ch, "+NAMB=%s\r\n", g_ldg.name_ble);
      return true;
    }
    if (!name_len_ok(param, 1))
    {
      reply_err(ch, "LEN");
      return true;
    }
    memset(g_ldg.name_ble, 0, sizeof(g_ldg.name_ble));
    memcpy(g_ldg.name_ble, param, strlen(param));
    ldg_config_save();
    ldg_ble_refresh_name();
    reply_ok(ch);
    return true;
  }

  if (!strcmp(cmd, "NAME"))
  {
    if (!has_param)
    {
      replyf(ch, "+NAME:%s\r\n", g_ldg.name_spp);
      return true;
    }
    if (!name_len_ok(param, 2))
    {
      reply_err(ch, "LEN");
      return true;
    }
    memset(g_ldg.name_spp, 0, sizeof(g_ldg.name_spp));
    memcpy(g_ldg.name_spp, param, strlen(param));
    ldg_config_save();
    ldg_spp_refresh_name();
    reply_raw(ch, "OK\r\n", 4);
    return true;
  }

  if (!strcmp(cmd, "INQ"))
  {
    /* 先回 +OK, 搜索结果以 +DEV= 主动上报, 结束报 +SINQ */
    reply_ok(ch);
    ldg_spp_inquiry_start();
    return true;
  }

  if (!strcmp(cmd, "SINQ"))
  {
    reply_ok(ch);
    ldg_spp_inquiry_stop();
    return true;
  }

  if (!strcmp(cmd, "CONA"))
  {
    uint8_t bda[6];
    if (!has_param || !parse_hex_exact(param, bda, sizeof(bda)))
    {
      reply_err(ch, has_param ? "PARAM" : "LEN");
      return true;
    }
    ldg_spp_connect_addr(bda);
    reply_ok(ch);
    return true;
  }

  if (!strcmp(cmd, "LADDR"))
  {
    if (has_param)
    {
      reply_err(ch, "UNSUPPORTED");
      return true;
    }
    uint8_t mac[6];
    ldg_ble_get_mac(mac);
    char str[13];
    mac_to_str(mac, str);
    replyf(ch, "+LADDR:%s\r\n", str);
    return true;
  }

  if (!strcmp(cmd, "DISC"))
  {
    if (!has_param)
    {
      ldg_ble_disconnect();
      ldg_ble_central_disconnect();
      ldg_spp_disconnect_all();
      reply_ok(ch);
      return true;
    }
    if (!parse_uint(param, 10, &value) || value > 7)
    {
      reply_err(ch, "PARAM");
      return true;
    }
    if (value == 0)
    {
      ldg_ble_disconnect();
      ldg_ble_central_disconnect();
    }
    else
    {
      ldg_spp_disconnect_slot((uint8_t)value);
    }
    reply_ok(ch);
    return true;
  }

  if (!strcmp(cmd, "STAT"))
  {
    if (has_param)
    {
      if (!parse_uint(param, 10, &value) || value > 7)
      {
        reply_err(ch, "PARAM");
        return true;
      }
      uint8_t online = 0;
      if (value == 0)
      {
        online = (ldg_ble_connected() || ldg_ble_central_ready()) ? 1 : 0;
      }
      else
      {
        online = ldg_spp_slot_online((uint8_t)value) ? 1 : 0;
      }
      replyf(ch, "+STAT=%u,%u\r\n", (unsigned)value, online);
      return true;
    }

    replyf(ch, "+STAT=0,%u\r\n", (ldg_ble_connected() || ldg_ble_central_ready()) ? 1 : 0);
    for (uint8_t slot = 1; slot <= 7; slot++)
    {
      replyf(ch, "+STAT=%u,%u\r\n", slot, ldg_spp_slot_online(slot) ? 1 : 0);
    }
    reply_ok(ch);
    return true;
  }

  if (!strcmp(cmd, "SPPADDR"))
  {
    if (!parse_uint(param, 10, &value) || value < 1 || value > 7)
    {
      reply_err(ch, has_param ? "PARAM" : "LEN");
      return true;
    }
    uint8_t bda[6] = {0};
    ldg_spp_slot_addr((uint8_t)value, bda);
    char str[13];
    mac_to_str(bda, str);
    replyf(ch, "+SPPADDR=%u,%s\r\n", (unsigned)value, str);
    return true;
  }

  if (!strcmp(cmd, "MTU"))
  {
    u8_param(ch, param, has_param, &g_ldg.mtu, 1, "MTU");
    return true;
  }

  if (!strcmp(cmd, "BAND"))
  {
    if (!has_param)
    {
      uint8_t bda[6] = {0};
      if (g_ldg.band_count > 0)
      {
        memcpy(bda, g_ldg.band[0], 6);
      }
      reply_mac(ch, "BAND", bda);
      return true;
    }

    uint8_t bda[6];
    if (!parse_hex_exact(param, bda, sizeof(bda)))
    {
      reply_err(ch, "PARAM");
      return true;
    }

    if (g_ldg.band_count == 0)
    {
      g_ldg.band_count = 1;
    }
    memcpy(g_ldg.band[0], bda, 6);
    ldg_config_save();
    reply_ok(ch);
    return true;
  }

  if (!strcmp(cmd, "BANDADD"))
  {
    uint8_t bda[6];
    if (!parse_hex_exact(param, bda, sizeof(bda)))
    {
      reply_err(ch, has_param ? "PARAM" : "LEN");
      return true;
    }
    if (!band_add(bda))
    {
      reply_err(ch, "BAND_FULL");
      return true;
    }
    ldg_config_save();
    reply_ok(ch);
    return true;
  }

  if (!strcmp(cmd, "BANDDEL"))
  {
    uint8_t bda[6];
    if (!parse_hex_exact(param, bda, sizeof(bda)))
    {
      reply_err(ch, has_param ? "PARAM" : "LEN");
      return true;
    }
    band_remove(bda);
    ldg_config_save();
    reply_ok(ch);
    return true;
  }

  if (!strcmp(cmd, "BANDLIST"))
  {
    for (uint8_t i = 0; i < g_ldg.band_count; i++)
    {
      char str[13];
      mac_to_str(g_ldg.band[i], str);
      bool online = false;
      for (uint8_t slot = 1; slot <= 7; slot++)
      {
        uint8_t bda[6];
        if (ldg_spp_slot_addr(slot, bda) && memcmp(bda, g_ldg.band[i], 6) == 0)
        {
          online = true;
          break;
        }
      }
      replyf(ch, "+BANDLIST=%u,%s,%s\r\n", i + 1, str, online ? "ONLINE" : "OFFLINE");
    }
    reply_ok(ch);
    return true;
  }

  if (!strcmp(cmd, "CLRBAND"))
  {
    memset(g_ldg.band, 0, sizeof(g_ldg.band));
    g_ldg.band_count = 0;
    ldg_config_save();
    reply_ok(ch);
    return true;
  }

  if (!strcmp(cmd, "SVR16UUID") || !strcmp(cmd, "RX16UUID") || !strcmp(cmd, "TX16UUID"))
  {
    uint16_t *field = !strcmp(cmd, "SVR16UUID") ? &g_ldg.uuid_svc
                      : !strcmp(cmd, "RX16UUID") ? &g_ldg.uuid_char
                                                 : &g_ldg.uuid_write;

    if (!has_param)
    {
      replyf(ch, "+%s=%04X\r\n", cmd, *field);
      return true;
    }

    uint8_t raw[2];
    if (!parse_hex_exact(param, raw, sizeof(raw)))
    {
      reply_err(ch, strlen(param) != 4 ? "LEN" : "PARAM");
      return true;
    }
    uint16_t uuid = (uint16_t)((raw[0] << 8) | raw[1]);
    if (uuid == 0)
    {
      reply_err(ch, "PARAM");
      return true;
    }

    uint16_t svc = g_ldg.uuid_svc;
    uint16_t chr = g_ldg.uuid_char;
    uint16_t wr = g_ldg.uuid_write;
    if (!strcmp(cmd, "SVR16UUID"))
      svc = uuid;
    else if (!strcmp(cmd, "RX16UUID"))
      chr = uuid;
    else
      wr = uuid;

    if (svc == chr || chr == wr || svc == wr)
    {
      reply_err(ch, "PARAM");
      return true;
    }

    g_ldg.uuid_svc = svc;
    g_ldg.uuid_char = chr;
    g_ldg.uuid_write = wr;
    ldg_config_save();
    reply_ok(ch);
    return true;
  }

  if (!strcmp(cmd, "SVR128UUID") || !strcmp(cmd, "TRX128UUID"))
  {
    uint8_t *field = !strcmp(cmd, "SVR128UUID") ? g_ldg.uuid_svc128 : g_ldg.uuid_trx128;

    if (!has_param)
    {
      char buf[33];
      for (size_t i = 0; i < 16; i++)
      {
        snprintf(buf + i * 2, 3, "%02X", field[i]);
      }
      replyf(ch, "+%s=%s\r\n", cmd, buf);
      return true;
    }

    if (strlen(param) != 32)
    {
      reply_err(ch, "LEN");
      return true;
    }
    if (!parse_hex_exact(param, field, 16))
    {
      reply_err(ch, "PARAM");
      return true;
    }
    ldg_config_save();
    reply_ok(ch);
    return true;
  }

  if (!strcmp(cmd, "BATT"))
  {
    u8_param(ch, param, has_param, &g_ldg.batt, 100, "BATT");
    return true;
  }

  if (!strcmp(cmd, "SLEEP"))
  {
    reply_err(ch, ldg_link_connected() ? "BUSY" : "UNSUPPORTED");
    return true;
  }

  /* ---- BLE 主机: 扫描 / 连接 BLE 从机 ---- */

  if (!strcmp(cmd, "BLESCAN"))
  {
    if (has_param)
    {
      reply_err(ch, "PARAM");
      return true;
    }
    /* 扫描中再发: 重启扫描(先回 +OK, 不会卡成永久 BUSY) */
    uint8_t was_scanning = ldg_ble_central_scanning();
    reply_ok(ch);
    if (was_scanning)
    {
      ldg_ble_central_scan_restart();
    }
    else
    {
      ldg_ble_central_scan_start();
    }
    return true;
  }

  if (!strcmp(cmd, "BLESCANSTOP"))
  {
    if (has_param)
    {
      reply_err(ch, "PARAM");
      return true;
    }
    reply_ok(ch);
    ldg_ble_central_scan_stop();
    return true;
  }

  if (!strcmp(cmd, "BLECON"))
  {
    if (!has_param)
    {
      reply_err(ch, "LEN");
      return true;
    }

    char buf[32];
    strncpy(buf, param, sizeof(buf) - 1);
    buf[sizeof(buf) - 1] = 0;

    char *comma = strchr(buf, ',');
    uint32_t addr_type = 0;
    bool type_given = false;
    if (comma != NULL)
    {
      *comma = 0;
      if (!parse_uint(skip_spaces(comma + 1), 10, &addr_type) || addr_type > 1)
      {
        reply_err(ch, "PARAM");
        return true;
      }
      type_given = true;
    }

    const char *addr_text = skip_spaces(buf);
    uint8_t bda[6];
    size_t addr_len = strlen(addr_text);
    if (addr_len > 2 && addr_text[0] == '0' && (addr_text[1] == 'x' || addr_text[1] == 'X'))
    {
      addr_len -= 2;
    }
    if (addr_len != 12)
    {
      reply_err(ch, "LEN");
      return true;
    }
    if (!parse_hex_exact(addr_text, bda, sizeof(bda)))
    {
      reply_err(ch, "PARAM");
      return true;
    }

    if (ldg_ble_connected() || ldg_ble_central_connected())
    {
      reply_err(ch, "BUSY");
      return true;
    }

    /* 没写 ,<类型> 时用上次扫描到的地址类型: 直接抄 +BLEDEV 的地址也能连上 */
    if (!type_given)
    {
      uint8_t cached = ldg_ble_central_addr_type_for(bda);
      if (cached != 0xFF)
      {
        addr_type = cached ? 1 : 0;
      }
    }

    /* 受理成功才回 +OK: 结果稍后用 +BLECON= / +BLECON:FAIL 主动上报。
     * 直接拒绝(蓝牙忙 / 主机未就绪)时只回错误, 否则一次请求会收到两行应答 */
    if (!ldg_ble_central_connect(bda, (uint8_t)addr_type))
    {
      reply_err(ch, "FAIL");
      return true;
    }
    reply_ok(ch);
    return true;
  }

  if (!strcmp(cmd, "BLEDISC"))
  {
    if (has_param)
    {
      reply_err(ch, "PARAM");
      return true;
    }
    ldg_ble_central_disconnect();
    reply_ok(ch);
    return true;
  }

  if (!strcmp(cmd, "BLEREAD"))
  {
    if (has_param)
    {
      reply_err(ch, "PARAM");
      return true;
    }
    if (!ldg_ble_central_read())
    {
      reply_err(ch, ldg_ble_central_ready() ? "FAIL" : "BUSY");
      return true;
    }
    reply_ok(ch);
    return true;
  }

  if (!strcmp(cmd, "BLESTAT"))
  {
    if (has_param)
    {
      reply_err(ch, "PARAM");
      return true;
    }
    uint8_t bda[6] = {0};
    bool online = ldg_ble_central_addr(bda);
    char str[13];
    mac_to_str(bda, str);
    /* 末尾两个数字是统计: 收到的通知包数 / 字节数, 用来判断"对端到底发没发" */
    replyf(ch, "+BLESTAT=%u,%s,%lu,%lu\r\n", online ? 1 : 0, str,
           (unsigned long)ldg_ble_central_rx_packets(),
           (unsigned long)ldg_ble_central_rx_bytes());
    return true;
  }

  if (!strcmp(cmd, "DELBOND"))
  {
    uint8_t bda[6];
    if (!parse_hex_exact(param, bda, sizeof(bda)))
    {
      reply_err(ch, has_param ? "PARAM" : "LEN");
      return true;
    }
    ldg_spp_del_bond(bda);
    reply_ok(ch);
    return true;
  }

  if (!strcmp(cmd, "KEY"))
  {
    if (has_param)
    {
      reply_err(ch, "PARAM");
      return true;
    }
    replyf(ch, "+KEY=%u,%d,%s\r\n", (unsigned)CONFIG_LDG_BT_AT_KEY_GPIO,
           ldg_at_key_level(), at_key_pressed() ? "pressed" : "released");
    return true;
  }

  if (!strcmp(cmd, "CSRV") || !strcmp(cmd, "CSRV128") ||
      !strcmp(cmd, "CWRITE") || !strcmp(cmd, "CWRITE128") ||
      !strcmp(cmd, "CNOTI") || !strcmp(cmd, "CNOTI128"))
  {
    ldg_cuuid_t field;
    if (!cuuid_target(cmd, &field))
    {
      reply_err(ch, "UNKNOWN");
      return true;
    }
    if (!has_param)
    {
      reply_cuuid(ch, cmd, &field);
      return true;
    }
    return cuuid_set(ch, cmd, param, &field);
  }

  if (!strcmp(cmd, "LOG"))
  {
    if (!has_param)
    {
      replyf(ch, "+LOG=%u\r\n", s_log_level);
      return true;
    }
    if (!parse_uint(param, 10, &value) || value > 4)
    {
      reply_err(ch, "PARAM");
      return true;
    }
    reply_ok(ch);
    apply_log_level((uint8_t)value);
    ESP_LOGI(TAG, "log level set to %u", (unsigned)value);
    return true;
  }

  if (!strcmp(cmd, "HELP"))
  {
    reply_help(ch);
    return true;
  }
  return false;
}

/* ---------- 行解析 ---------- */

static bool line_is_at(const char *line)
{
  return (line[0] == 'A' || line[0] == 'a') && (line[1] == 'T' || line[1] == 't');
}

/* 命令名按长度从长到短排列, 避免 BAND/BANDLIST、CSRV/CSRV128 等前缀冲突 */
static const char *const s_commands[] = {
    "BLESCANSTOP",
    "SVR128UUID",
    "TRX128UUID",
    "CWRITE128",
    "SVR16UUID",
    "CNOTI128",
    "BANDLIST",
    "RX16UUID",
    "TX16UUID",
    "BLEDISC",
    "BLEREAD",
    "BLESTAT",
    "BLESCAN",
    "BANDADD",
    "BANDDEL",
    "CLRBAND",
    "DEFAULT",
    "DELBOND",
    "SPPADDR",
    "CWRITE",
    "VERSION",
    "BTMODE",
    "PARITY",
    "BLECON",
    "CSRV128",
    "ENLOG",
    "LADDR",
    "RESET",
    "SLEEP",
    "CNOTI",
    "BAND",
    "BAUD",
    "BATT",
    "CONA",
    "CSRV",
    "DISC",
    "HELP",
    "LOG",
    "NAME",
    "NAMB",
    "SINQ",
    "STAT",
    "TYPE",
    "INQ",
    "KEY",
    "MTU",
    "PIN",
};
static bool prefix_ci(const char *text, const char *prefix)
{
  while (*prefix)
  {
    if (toupper((unsigned char)*text) != *prefix)
    {
      return false;
    }
    text++;
    prefix++;
  }
  return true;
}

static const char *match_command(const char *text)
{
  for (size_t i = 0; i < sizeof(s_commands) / sizeof(s_commands[0]); i++)
  {
    if (prefix_ci(text, s_commands[i]))
    {
      return s_commands[i];
    }
  }
  return NULL;
}

static void handle_line(const char *raw, ldg_channel_t ch)
{
  char line[LDG_AT_LINE_MAX];
  strncpy(line, raw, sizeof(line) - 1);
  line[sizeof(line) - 1] = 0;

  size_t len = strlen(line);
  while (len > 0 && (line[len - 1] == '\r' || line[len - 1] == '\n' ||
                     line[len - 1] == ' ' || line[len - 1] == '\t'))
  {
    line[--len] = 0;
  }

  const char *s = skip_spaces(line);
  if (*s == 0)
  {
    return;
  }

  ESP_LOGI(TAG, "<- [%s] %s", ch_name(ch), s);

  if (!line_is_at(s))
  {
    reply_err(ch, "UNKNOWN");
    return;
  }
  s += 2;

  if (*s == 0)
  {
    reply_ok(ch);
    return;
  }

  if (*s != '+')
  {
    reply_err(ch, "UNKNOWN");
    return;
  }
  s++;

  const char *cmd = match_command(s);
  if (cmd == NULL)
  {
    reply_err(ch, "UNKNOWN");
    return;
  }

  const char *param = skip_spaces(s + strlen(cmd));
  if (*param == '=')
  {
    param = skip_spaces(param + 1);
  }

  if (!dispatch(cmd, param, *param != 0, ch))
  {
    reply_err(ch, "UNKNOWN");
  }
}

static void feed(ldg_channel_t ch, uint8_t slot, const uint8_t *data, size_t len)
{
  ldg_line_t *line = &s_lines[ch];

  for (size_t i = 0; i < len; i++)
  {
    char c = (char)data[i];
    if (c == '\r' || c == '\n')
    {
      if (line->len > 0 && s_cmd_mutex != NULL)
      {
        line->buf[line->len] = 0;
        xSemaphoreTake(s_cmd_mutex, portMAX_DELAY);
        s_reply_slot = slot;
        handle_line(line->buf, ch);
        xSemaphoreGive(s_cmd_mutex);
      }
      line->len = 0;
      continue;
    }

    /* 行首只接受 'A'/'a' (及空白): 串口上偶发的杂散字节(如 ETX 0x03)会把下一条
     * 指令的行首污染成 "0x03AT+CONA..." 从而整条失效, 这里直接丢掉 */
    if (line->len == 0 && c != 'A' && c != 'a' && c != ' ' && c != '\t')
    {
      continue;
    }

    if (line->len < sizeof(line->buf) - 1)
    {
      line->buf[line->len++] = c;
    }
    else
    {
      line->len = 0;
      if (s_cmd_mutex != NULL)
      {
        xSemaphoreTake(s_cmd_mutex, portMAX_DELAY);
        reply_err(ch, "LEN");
        xSemaphoreGive(s_cmd_mutex);
      }
    }
  }
}

/* ---------- 链路 ---------- */

bool ldg_link_connected(void)
{
  /* BLE 主机要等找到服务和特征 (+BLEREADY:OK) 才算可透传, 否则串口 AT 会被当成数据吞掉 */
  return ldg_ble_connected() || ldg_ble_central_ready() || ldg_spp_connected();
}

void ldg_link_broadcast(const uint8_t *data, size_t len)
{
  ldg_ble_notify(data, len);
  ldg_ble_central_write(data, len);
  ldg_spp_write_all(data, len);
}

void ldg_at_init(void)
{
  s_cmd_mutex = xSemaphoreCreateMutex();

  /* 启动即套用默认日志级别: 把蓝牙协议栈/控制器的内部 INFO/WARN 压掉,
   * 只留错误 (需要时用 AT+LOG4 放出来) */
  apply_log_level(s_log_level);

  if (CONFIG_LDG_BT_AT_KEY_GPIO >= 0)
  {
    gpio_config_t cfg = {
        .pin_bit_mask = 1ULL << CONFIG_LDG_BT_AT_KEY_GPIO,
        .mode = GPIO_MODE_INPUT,
        .pull_up_en = GPIO_PULLUP_ENABLE,
        .pull_down_en = GPIO_PULLDOWN_DISABLE,
        .intr_type = GPIO_INTR_DISABLE,
    };
    esp_err_t err = gpio_config(&cfg);
    if (err == ESP_OK)
    {
      s_at_key_ready = true;
      ESP_LOGI(TAG, "AT key on GPIO%d (pull-up, active low), level=%d",
               CONFIG_LDG_BT_AT_KEY_GPIO, gpio_get_level(CONFIG_LDG_BT_AT_KEY_GPIO));
    }
    else
    {
      ESP_LOGE(TAG, "AT key GPIO%d config failed: %s", CONFIG_LDG_BT_AT_KEY_GPIO,
               esp_err_to_name(err));
    }
  }
  else
  {
    ESP_LOGI(TAG, "AT key disabled (CONFIG_LDG_BT_AT_KEY_GPIO < 0)");
  }
}

void ldg_at_uart_rx(const uint8_t *data, size_t len)
{
  if (at_mode())
  {
    feed(LDG_CH_UART, 0, data, len);
    return;
  }

  /* 透传: 丢掉之前残留的半条 AT 行, 保证数据不被打断 */
  s_lines[LDG_CH_UART].len = 0;
  ldg_link_broadcast(data, len);
}

void ldg_at_ble_rx(const uint8_t *data, size_t len)
{
  if (at_mode())
  {
    feed(LDG_CH_BLE, 0, data, len);
    return;
  }

  s_lines[LDG_CH_BLE].len = 0;
  ldg_uart_write(data, len);
}

void ldg_at_spp_rx(uint8_t slot, const uint8_t *data, size_t len)
{
  if (at_mode())
  {
    feed(LDG_CH_SPP, slot, data, len);
    return;
  }

  s_lines[LDG_CH_SPP].len = 0;
  ldg_uart_write(data, len);
}

void ldg_at_ble_central_rx(const uint8_t *data, size_t len)
{
  /* 从机链路的数据只在按住 BOOT 时才当 AT 指令, 平时(含 ready 之前)一律转串口。
   * 不再多判 !ldg_ble_central_connected(): 数据不可能早于链路建立到达,
   * 那个条件只在断开后还残留通知事件时成立, 此时更该当数据转给串口。 */
  if (at_key_pressed())
  {
    feed(LDG_CH_BLE_M, 0, data, len);
    return;
  }

  s_lines[LDG_CH_BLE_M].len = 0;
  ldg_uart_write(data, len);
}
