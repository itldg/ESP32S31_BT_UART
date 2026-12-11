/*
 * ldg_at 解析器的主机测试 (不需要 ESP32 硬件)
 *
 * 构建并运行 (在工程根目录):
 *   gcc -std=gnu99 -Wall -Wextra -I components/ldg_bt/test/stub -I components/ldg_bt \
 *       components/ldg_bt/test/test_at.c components/ldg_bt/ldg_at.c -o test_at
 *   ./test_at
 */
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "ldg_internal.h"

#include "esp_err.h"
#include "esp_system.h"
#include "freertos/FreeRTOS.h"
#include "freertos/semphr.h"
#include "freertos/task.h"
#include "nvs_flash.h"

ldg_params_t g_ldg;

/* BOOT 键模拟: 测试里改成 0 表示按下 */
int g_test_at_key_level = 1;

static char ble_out[8192];
static size_t ble_len;
static char uart_out[8192];
static size_t uart_len;
static char spp_out[8192];
static size_t spp_len;
static uint8_t spp_last_slot;

static int failures;
static int save_count;
static int apply_count;
static int ble_disconnect_count;
static int spp_disconnect_all_count;
static int spp_disconnect_slot;
static int erase_count;
static int restart_count;
static uint32_t restart_delay;
static int ble_name_refresh_count;
static int spp_name_refresh_count;
static int inquiry_start_count;
static int inquiry_stop_count;
static int spp_connect_count;
static int spp_delbond_count;
static uint8_t spp_connect_bda[6];
static int spp_write_all_count;
static char ble_m_out[4096];
static size_t ble_m_len;
static int ble_m_write_count;
static int central_connect_count;
static uint8_t central_connect_bda[6];
static uint8_t central_connect_type;
static int central_disconnect_count;
static int central_scan_start_count;
static int central_scan_stop_count;
static int central_read_count;
static bool g_central_connected;
static bool g_central_ready;
static bool g_central_connect_ok = true;
static bool g_central_scanning;
static uint8_t g_central_bda[6];
static bool g_ble_connected;
static bool g_spp_connected;
static bool g_spp_online[8];

/* ---------- 被 ldg_at.c 依赖的桩实现 ---------- */

static void append(char *buf, size_t *len, const uint8_t *data, size_t n)
{
  if (*len + n < 8191)
  {
    memcpy(buf + *len, data, n);
    *len += n;
    buf[*len] = 0;
  }
}

void ldg_uart_write(const uint8_t *data, size_t len) { append(uart_out, &uart_len, data, len); }
void ldg_uart_write_staged(const uint8_t *data, size_t len) { append(uart_out, &uart_len, data, len); }
void ldg_uart_apply_config(void) { apply_count++; }
void ldg_ble_notify(const uint8_t *data, size_t len) { append(ble_out, &ble_len, data, len); }
bool ldg_ble_connected(void) { return g_ble_connected; }
void ldg_ble_refresh_name(void) { ble_name_refresh_count++; }
void ldg_ble_disconnect(void) { ble_disconnect_count++; g_ble_connected = false; }

void ldg_ble_get_mac(uint8_t mac[6])
{
  static const uint8_t fixed[6] = {0x11, 0x22, 0x33, 0x44, 0x55, 0x66};
  memcpy(mac, fixed, 6);
}

bool ldg_spp_connected(void) { return g_spp_connected; }
void ldg_spp_write_all(const uint8_t *data, size_t len)
{
  spp_write_all_count++;
  append(spp_out, &spp_len, data, len);
}
bool ldg_spp_write_slot(uint8_t slot, const uint8_t *data, size_t len)
{
  spp_last_slot = slot;
  append(spp_out, &spp_len, data, len);
  return true;
}
bool ldg_spp_slot_online(uint8_t slot) { return slot < 8 && g_spp_online[slot]; }
bool ldg_spp_slot_addr(uint8_t slot, uint8_t bda[6])
{
  memset(bda, 0, 6);
  return ldg_spp_slot_online(slot);
}
void ldg_spp_disconnect_slot(uint8_t slot) { spp_disconnect_slot = slot; }
void ldg_spp_disconnect_all(void)
{
  spp_disconnect_all_count++;
  g_spp_connected = false;
}
void ldg_spp_refresh_name(void) { spp_name_refresh_count++; }
void ldg_spp_inquiry_start(void) { inquiry_start_count++; }
void ldg_spp_inquiry_stop(void) { inquiry_stop_count++; }
void ldg_spp_connect_addr(const uint8_t bda[6])
{
  spp_connect_count++;
  memcpy(spp_connect_bda, bda, 6);
}
void ldg_spp_retry_pending(void) {}
void ldg_spp_del_bond(const uint8_t bda[6])
{
  (void)bda;
  spp_delbond_count++;
}

/* ---- BLE 主机桩 ---- */

bool ldg_ble_central_connected(void) { return g_central_connected; }
bool ldg_ble_central_ready(void) { return g_central_ready; }
bool ldg_ble_central_read(void)
{
  if (!g_central_ready)
  {
    return false;
  }
  central_read_count++;
  return true;
}
uint32_t ldg_ble_central_rx_packets(void) { return 0; }
uint32_t ldg_ble_central_rx_bytes(void) { return 0; }
bool ldg_ble_central_scanning(void) { return g_central_scanning; }
bool ldg_ble_central_write(const uint8_t *data, size_t len)
{
  ble_m_write_count++;
  append(ble_m_out, &ble_m_len, data, len);
  return true;
}
void ldg_ble_central_disconnect(void)
{
  central_disconnect_count++;
  g_central_connected = false;
  g_central_ready = false;
}
bool ldg_ble_central_addr(uint8_t addr[6])
{
  memcpy(addr, g_central_bda, 6);
  return g_central_connected;
}
bool ldg_ble_central_connect(const uint8_t addr[6], uint8_t addr_type)
{
  central_connect_count++;
  memcpy(central_connect_bda, addr, 6);
  central_connect_type = addr_type;
  return g_central_connect_ok;
}
/* 测试里没有真实扫描缓存: 一律当作「没扫到过」 */
uint8_t ldg_ble_central_addr_type_for(const uint8_t addr[6])
{
  (void)addr;
  return 0xFF;
}
void ldg_ble_central_scan_start(void) { central_scan_start_count++; g_central_scanning = true; }
void ldg_ble_central_scan_stop(void) { central_scan_stop_count++; g_central_scanning = false; }
void ldg_ble_central_scan_restart(void)
{
  if (g_central_scanning)
  {
    central_scan_stop_count++;
    g_central_scanning = false;
  }
  central_scan_start_count++;
  g_central_scanning = true;
}

void ldg_config_save(void) { save_count++; }
void nvs_flash_erase(void) { erase_count++; }
void esp_restart(void) {}

char ldg_baud_to_char(uint8_t idx)
{
  if (idx < 1 || idx > 16)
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

SemaphoreHandle_t xSemaphoreCreateMutex(void) { return (SemaphoreHandle_t)1; }
int xSemaphoreTake(SemaphoreHandle_t sem, TickType_t ticks) { (void)sem; (void)ticks; return 1; }
int xSemaphoreGive(SemaphoreHandle_t sem) { (void)sem; return 1; }

int xTaskCreate(TaskFunction_t fn, const char *name, uint32_t stack_depth, void *arg,
                unsigned int prio, TaskHandle_t *handle)
{
  (void)fn; (void)name; (void)stack_depth; (void)prio; (void)handle;
  restart_count++;
  restart_delay = (uint32_t)(uintptr_t)arg;
  return pdPASS;
}

void vTaskDelay(TickType_t ticks) { (void)ticks; }

/* ---------- 断言辅助 ---------- */

static void defaults(void)
{
  memset(&g_ldg, 0, sizeof(g_ldg));
  g_ldg.btmode = 1;
  strcpy(g_ldg.name_spp, "LDG_SPP");
  strcpy(g_ldg.name_ble, "LDG_BLE");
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

  g_ldg.uuid_c_svc_len = 2;
  g_ldg.uuid_c_write_len = 2;
  g_ldg.uuid_c_noti_len = 2;
  g_ldg.uuid_c_svc = 0xFFE0;
  g_ldg.uuid_c_write = 0xFFE2;
  g_ldg.uuid_c_noti = 0xFFE1;

  memset(g_central_bda, 0, sizeof(g_central_bda));
  g_ldg.band_count = 0;
}

static void reset_buffers(void)
{
  ble_out[0] = 0;
  ble_len = 0;
  uart_out[0] = 0;
  uart_len = 0;
  spp_out[0] = 0;
  spp_len = 0;
  ble_m_out[0] = 0;
  ble_m_len = 0;
  spp_last_slot = 0;
}

static void escape(const char *s, char *dst, size_t dst_len)
{
  size_t j = 0;
  for (size_t i = 0; s[i] && j + 4 < dst_len; i++)
  {
    if (s[i] == '\r' || s[i] == '\n')
    {
      dst[j++] = '\\';
      dst[j++] = (s[i] == '\r') ? 'r' : 'n';
    }
    else
    {
      dst[j++] = s[i];
    }
  }
  dst[j] = 0;
}

static void expect_buffer(const char *name, const char *label, const char *got, const char *expected)
{
  if (strcmp(got, expected) != 0)
  {
    char got_esc[512], want_esc[512];
    escape(got, got_esc, sizeof(got_esc));
    escape(expected, want_esc, sizeof(want_esc));
    printf("FAIL %-28s %s=\"%s\" want=\"%s\"\n", name, label, got_esc, want_esc);
    failures++;
  }
}

static void expect(const char *name, const char *expected)
{
  expect_buffer(name, "ble", ble_out, expected);
}

static void expect_uart(const char *name, const char *expected)
{
  expect_buffer(name, "uart", uart_out, expected);
}

static void expect_spp(const char *name, const char *expected)
{
  expect_buffer(name, "spp", spp_out, expected);
}

static void expect_int(const char *name, int got, int want)
{
  if (got != want)
  {
    printf("FAIL %-28s got=%d want=%d\n", name, got, want);
    failures++;
  }
}

static void expect_str(const char *name, const char *got, const char *want)
{
  if (strcmp(got, want) != 0)
  {
    printf("FAIL %-28s got=\"%s\" want=\"%s\"\n", name, got, want);
    failures++;
  }
}

static void cmd(const char *text)
{
  char line[360];
  snprintf(line, sizeof(line), "%s\r\n", text);
  reset_buffers();
  ldg_at_ble_rx((const uint8_t *)line, strlen(line));
}

static void cmd_uart(const char *text)
{
  char line[360];
  snprintf(line, sizeof(line), "%s\r\n", text);
  reset_buffers();
  ldg_at_uart_rx((const uint8_t *)line, strlen(line));
}

static void cmd_spp(uint8_t slot, const char *text)
{
  char line[360];
  snprintf(line, sizeof(line), "%s\r\n", text);
  reset_buffers();
  ldg_at_spp_rx(slot, (const uint8_t *)line, strlen(line));
}

static void cmd_central(const char *text)
{
  char line[360];
  snprintf(line, sizeof(line), "%s\r\n", text);
  reset_buffers();
  ldg_at_ble_central_rx((const uint8_t *)line, strlen(line));
}

int main(void)
{
  defaults();
  ldg_at_init();

  cmd("AT");
  expect("AT", "+OK\r\n");

  cmd("at");
  expect("at", "+OK\r\n");

  cmd("AT+VERSION");
  expect("VERSION", "+LDG-BT-V2.0.0\r\n");

  cmd("AT+LADDR");
  expect("LADDR", "+LADDR:112233445566\r\n");

  cmd("AT+LOG");
  expect("LOG query", "+LOG=3\r\n");

  cmd("AT+LOG4");
  expect("LOG set", "+OK\r\n");

  cmd("AT+LOG");
  expect("LOG query after set", "+LOG=4\r\n");

  cmd("AT+LOG5");
  expect("LOG bad", "+ERR=PARAM\r\n");

  cmd("AT+LOG3");

  cmd("AT+KEY");
  expect("KEY query", "+KEY=61,1,released\r\n");

  cmd("AT+HELP");
  if (strncmp(ble_out, "+HELP=", 6) != 0)
  {
    printf("FAIL %-28s got=\"%s\"\n", "HELP", ble_out);
    failures++;
  }

  /* ---- 名称 ---- */

  cmd("AT+NAME");
  expect("NAME query", "+NAME:LDG_SPP\r\n");

  cmd("AT+NAME1234");
  expect("NAME set", "OK\r\n");
  expect_str("NAME value", g_ldg.name_spp, "1234");
  expect_int("NAME refresh", spp_name_refresh_count, 1);

  cmd("AT+NAMEA");
  expect("NAME too short", "+ERR=LEN\r\n");

  cmd("AT+NAME1234567890123456789");
  expect("NAME too long", "+ERR=LEN\r\n");

  cmd("AT+NAMB");
  expect("NAMB query", "+NAMB=LDG_BLE\r\n");

  cmd("AT+NAMBMyDev");
  expect("NAMB set", "+OK\r\n");
  expect_str("NAMB value", g_ldg.name_ble, "MyDev");
  expect_int("NAMB refresh", ble_name_refresh_count, 1);

  cmd("AT+NAMB1234567890123456789");
  expect("NAMB too long", "+ERR=LEN\r\n");

  /* ---- 工作模式 / 串口 ---- */

  cmd("AT+BTMODE");
  expect("BTMODE query", "+BTMODE=1\r\n");

  cmd("AT+BTMODE2");
  expect("BTMODE set", "+OK\r\n");
  expect_int("BTMODE value", g_ldg.btmode, 2);

  cmd("AT+BTMODE5");
  expect("BTMODE bad", "+ERR=PARAM\r\n");

  cmd("AT+BAUD");
  expect("BAUD query", "+BAUD=4\r\n");

  cmd("AT+BAUD8");
  expect("BAUD set", "+OK\r\n");
  expect_int("BAUD value", g_ldg.baud, 8);
  expect_int("BAUD apply", apply_count, 1);

  cmd("AT+BAUDG");
  expect("BAUD G", "+OK\r\n");
  expect_int("BAUD G value", g_ldg.baud, 16);

  cmd("AT+BAUD0");
  expect("BAUD zero", "+ERR=PARAM\r\n");

  cmd("AT+PARITY2");
  expect("PARITY set", "+OK\r\n");
  expect_int("PARITY value", g_ldg.parity, 2);
  expect_int("PARITY apply", apply_count, 3);

  cmd("AT+PARITY3");
  expect("PARITY bad", "+ERR=PARAM\r\n");

  cmd("AT+MTU1");
  expect("MTU set", "+OK\r\n");

  cmd("AT+MTU");
  expect("MTU query", "+MTU=1\r\n");

  cmd("AT+ENLOG0");
  expect("ENLOG set", "+OK\r\n");

  cmd("AT+ENLOG");
  expect("ENLOG query", "+ENLOG=0\r\n");

  g_ldg.enlog = 1;

  /* ---- 配对 ---- */

  cmd("AT+PIN");
  expect("PIN query", "+PIN=1234\r\n");

  cmd("AT+PIN123456");
  expect("PIN six digits", "+OK\r\n");

  cmd("AT+PIN");
  expect("PIN query long", "+PIN=123456\r\n");

  cmd("AT+PIN12");
  expect("PIN short", "+ERR=LEN\r\n");

  cmd("AT+PINabcd");
  expect("PIN non-digit", "+ERR=PARAM\r\n");

  cmd("AT+TYPE1");
  expect("TYPE set", "+OK\r\n");
  expect_int("TYPE value", g_ldg.type, 1);

  cmd("AT+TYPE2");
  expect("TYPE bad", "+ERR=PARAM\r\n");

  /* ---- 状态 ---- */

  cmd("AT+STAT0");
  expect("STAT ble", "+STAT=0,0\r\n");

  cmd_uart("AT+STAT0");
  expect_uart("STAT over uart", "+STAT=0,0\r\n");

  g_ble_connected = true;
  g_spp_online[1] = true;
  g_spp_connected = true;
  /* 已连接时默认透传, 这一段测 AT 指令 -> 相当于按住 BOOT 键 */
  g_test_at_key_level = 0;

  cmd("AT+STAT");
  expect("STAT all",
         "+STAT=0,1\r\n+STAT=1,1\r\n+STAT=2,0\r\n+STAT=3,0\r\n"
         "+STAT=4,0\r\n+STAT=5,0\r\n+STAT=6,0\r\n+STAT=7,0\r\n+OK\r\n");

  cmd("AT+STAT8");
  expect("STAT bad", "+ERR=PARAM\r\n");

  cmd("AT+SPPADDR1");
  expect("SPPADDR", "+SPPADDR=1,000000000000\r\n");

  cmd("AT+SPPADDR0");
  expect("SPPADDR bad", "+ERR=PARAM\r\n");

  /* ---- 连接 / 断开 ---- */

  cmd("AT+CONA001122334455");
  expect("CONA", "+OK\r\n");
  expect_int("CONA count", spp_connect_count, 1);
  if (spp_connect_bda[0] != 0x00 || spp_connect_bda[5] != 0x55)
  {
    printf("FAIL %-28s bad address\n", "CONA address");
    failures++;
  }

  cmd("AT+CONA00112233");
  expect("CONA short", "+ERR=PARAM\r\n");

  /* +DEV 输出的地址带 0x 前缀, 直接复制粘贴过来也要能用 */
  cmd("AT+CONA0x001122334455");
  expect("CONA 0x prefix", "+OK\r\n");

  cmd("AT+DELBOND001122334455");
  expect("DELBOND", "+OK\r\n");
  expect_int("DELBOND count", spp_delbond_count, 1);

  cmd("AT+DELBOND00112233");
  expect("DELBOND short", "+ERR=PARAM\r\n");

  cmd("AT+INQ");
  expect("INQ", "+OK\r\n");
  expect_int("INQ start", inquiry_start_count, 1);

  cmd("AT+SINQ");
  expect("SINQ", "+OK\r\n");
  expect_int("SINQ stop", inquiry_stop_count, 1);

  cmd("AT+DISC3");
  expect("DISC slot", "+OK\r\n");
  expect_int("DISC slot value", spp_disconnect_slot, 3);

  cmd("AT+DISC8");
  expect("DISC bad", "+ERR=PARAM\r\n");

  cmd("AT+DISC");
  expect("DISC all", "+OK\r\n");
  expect_int("DISC ble", ble_disconnect_count, 1);
  expect_int("DISC spp", spp_disconnect_all_count, 1);

  g_ble_connected = false;
  g_spp_online[1] = false;
  g_spp_connected = false;
  g_test_at_key_level = 1;

  /* ---- 绑定表 ---- */

  cmd("AT+BAND");
  expect("BAND empty", "+BAND=000000000000\r\n");

  cmd("AT+BAND001122334455");
  expect("BAND set", "+OK\r\n");

  cmd("AT+BAND");
  expect("BAND query", "+BAND=001122334455\r\n");

  cmd("AT+BANDADD001122334466");
  expect("BANDADD", "+OK\r\n");

  cmd("AT+BANDLIST");
  expect("BANDLIST",
         "+BANDLIST=1,001122334455,OFFLINE\r\n+BANDLIST=2,001122334466,OFFLINE\r\n+OK\r\n");

  cmd("AT+BANDDEL001122334466");
  expect("BANDDEL", "+OK\r\n");

  cmd("AT+BANDLIST");
  expect("BANDLIST one", "+BANDLIST=1,001122334455,OFFLINE\r\n+OK\r\n");

  cmd("AT+CLRBAND");
  expect("CLRBAND", "+OK\r\n");
  expect_int("CLRBAND count", g_ldg.band_count, 0);

  cmd("AT+BANDADD001122334455");
  cmd("AT+BANDADD001122334456");
  cmd("AT+BANDADD001122334457");
  cmd("AT+BANDADD001122334458");
  cmd("AT+BANDADD001122334459");
  cmd("AT+BANDADD00112233445A");
  cmd("AT+BANDADD00112233445B");
  cmd("AT+BANDADD00112233445C");
  expect("BANDADD full", "+ERR=BAND_FULL\r\n");

  cmd("AT+CLRBAND");

  /* ---- BLE UUID ---- */

  cmd("AT+SVR16UUID");
  expect("SVR16UUID query", "+SVR16UUID=FFE0\r\n");

  cmd("AT+SVR16UUIDFFF0");
  expect("SVR16UUID set", "+OK\r\n");
  expect_int("SVR16UUID value", g_ldg.uuid_svc, 0xFFF0);

  cmd("AT+SVR16UUIDFFE1");
  expect("SVR16UUID conflict", "+ERR=PARAM\r\n");

  cmd("AT+SVR16UUIDFFF");
  expect("SVR16UUID short", "+ERR=LEN\r\n");

  cmd("AT+RX16UUIDFFF1");
  expect("RX16UUID set", "+OK\r\n");

  cmd("AT+TX16UUIDFFF2");
  expect("TX16UUID set", "+OK\r\n");

  cmd("AT+SVR128UUID");
  expect("SVR128UUID query", "+SVR128UUID=E7810A7173AE499D8C15FAA9AEF0C3F2\r\n");

  cmd("AT+TRX128UUID");
  expect("TRX128UUID query", "+TRX128UUID=BEF8D6C99C214C9EB632BD58C1009F9F\r\n");

  cmd("AT+SVR128UUID00112233445566778899AABBCCDDEEFF");
  expect("SVR128UUID set", "+OK\r\n");
  expect_int("SVR128UUID first byte", g_ldg.uuid_svc128[0], 0x00);

  cmd("AT+SVR128UUID0011");
  expect("SVR128UUID short", "+ERR=LEN\r\n");

  cmd("AT+TRX128UUIDZZ112233445566778899AABBCCDDEEFF");
  expect("TRX128UUID bad", "+ERR=PARAM\r\n");

  /* ---- 其他 ---- */

  cmd("AT+BATT55");
  expect("BATT set", "+OK\r\n");

  cmd("AT+BATT");
  expect("BATT query", "+BATT=55\r\n");

  cmd("AT+BATT101");
  expect("BATT bad", "+ERR=PARAM\r\n");

  cmd("AT+SLEEP");
  expect("SLEEP idle", "+ERR=UNSUPPORTED\r\n");

  g_ble_connected = true;
  g_test_at_key_level = 0;
  cmd("AT+SLEEP");
  expect("SLEEP busy", "+ERR=BUSY\r\n");
  g_test_at_key_level = 1;
  g_ble_connected = false;

  cmd("AT+RESET");
  expect("RESET", "+OK\r\n");
  expect_int("RESET count", restart_count, 1);
  expect_int("RESET delay", (int)restart_delay, 300);

  cmd("AT+DEFAULT");
  expect("DEFAULT", "+OK\r\n");
  expect_int("DEFAULT erase", erase_count, 1);

  cmd("AT+FOO");
  expect("unknown cmd", "+ERR=UNKNOWN\r\n");

  cmd("AT+");
  expect("empty cmd", "+ERR=UNKNOWN\r\n");

  cmd("HELLO");
  expect("not AT ignored", "");

  /* 行首偶发杂散字节(如 ETX 0x03)不能污染下一条指令 */
  {
    reset_buffers();
    const uint8_t junk[] = {0x03, 'A', 'T', '+', 'V', 'E', 'R', 'S', 'I', 'O', 'N', '\r', '\n'};
    ldg_at_uart_rx(junk, sizeof(junk));
    expect_uart("stray byte recovery", "+LDG-BT-V2.0.0\r\n");
  }

  cmd("AT+NAME=foo");
  expect("NAME with =", "OK\r\n");
  expect_str("NAME with = value", g_ldg.name_spp, "foo");

  /* ---- SPP 通道: AT 回包必须回到同一条链路 ---- */

  cmd_spp(2, "AT");
  expect_spp("SPP AT", "+OK\r\n");
  expect_int("SPP reply slot", spp_last_slot, 2);
  expect("SPP AT not on ble", "");

  /* ---- BLE 主机: 扫描 / 连接 / 断开 ---- */

  cmd("AT+CSRV");
  expect("CSRV query", "+CSRV=FFE0\r\n");

  cmd("AT+CWRITE");
  expect("CWRITE query", "+CWRITE=FFE2\r\n");

  cmd("AT+CNOTI");
  expect("CNOTI query", "+CNOTI=FFE1\r\n");

  cmd("AT+CSRV0000");
  expect("CSRV zero", "+ERR=PARAM\r\n");

  cmd("AT+CSRVFFF");
  expect("CSRV short", "+ERR=LEN\r\n");

  cmd("AT+CSRVFFE2");
  expect("CSRV conflict", "+ERR=PARAM\r\n");

  cmd("AT+CSRVFFF0");
  expect("CSRV set", "+OK\r\n");
  expect_int("CSRV value", g_ldg.uuid_c_svc, 0xFFF0);

  cmd("AT+CNOTI128BEF8D6C99C214C9EB632BD58C1009F9F");
  expect("CNOTI128 set", "+OK\r\n");
  expect_int("CNOTI128 len", g_ldg.uuid_c_noti_len, 16);

  cmd("AT+CNOTI128");
  expect("CNOTI128 query", "+CNOTI128=BEF8D6C99C214C9EB632BD58C1009F9F\r\n");

  cmd("AT+CNOTI1280011");
  expect("CNOTI128 short", "+ERR=LEN\r\n");

  cmd("AT+CSRV128ZZ112233445566778899AABBCCDDEEFF");
  expect("CSRV128 bad", "+ERR=PARAM\r\n");

  cmd("AT+CNOTIFFE1");
  expect("CNOTI back to 16-bit", "+OK\r\n");
  expect_int("CNOTI len back", g_ldg.uuid_c_noti_len, 2);

  cmd("AT+CSRVFFE0");

  cmd("AT+BLESTAT");
  expect("BLESTAT idle", "+BLESTAT=0,000000000000,0,0\r\n");

  cmd("AT+BLESCAN");
  expect("BLESCAN", "+OK\r\n");
  expect_int("BLESCAN start", central_scan_start_count, 1);

  cmd("AT+BLESCAN");
  expect("BLESCAN again -> restart", "+OK\r\n");
  expect_int("BLESCAN restart", central_scan_start_count, 2);

  cmd("AT+BLESCANSTOP");
  expect("BLESCANSTOP", "+OK\r\n");
  expect_int("BLESCANSTOP", central_scan_stop_count, 2);

  cmd("AT+BLECON");
  expect("BLECON missing", "+ERR=LEN\r\n");

  cmd("AT+BLECON00112233");
  expect("BLECON short", "+ERR=LEN\r\n");

  cmd("AT+BLECON00112233445Z");
  expect("BLECON bad", "+ERR=PARAM\r\n");

  cmd("AT+BLECON001122334455");
  expect("BLECON", "+OK\r\n");
  expect_int("BLECON count", central_connect_count, 1);
  expect_int("BLECON type", central_connect_type, 0);
  if (central_connect_bda[0] != 0x00 || central_connect_bda[5] != 0x55)
  {
    printf("FAIL %-28s bad address\n", "BLECON address");
    failures++;
  }

  cmd("AT+BLECON001122334466,1");
  expect("BLECON type 1", "+OK\r\n");
  expect_int("BLECON type 1 value", central_connect_type, 1);

  cmd("AT+BLECON001122334455,2");
  expect("BLECON type bad", "+ERR=PARAM\r\n");

  /* 被拒绝时只回错误: 不能既回 +OK 又回 +ERR (调用方会当成两条应答) */
  g_central_connect_ok = false;
  cmd("AT+BLECON001122334477");
  expect("BLECON refused", "+ERR=FAIL\r\n");
  g_central_connect_ok = true;

  g_central_connected = true;
  g_central_ready = true;
  g_test_at_key_level = 0; /* 已就绪 -> 默认透传, 测 AT 需按住 BOOT */
  static const uint8_t peer_bda[6] = {0xAA, 0xBB, 0xCC, 0xDD, 0xEE, 0xFF};
  memcpy(g_central_bda, peer_bda, 6);

  cmd("AT+BLESTAT");
  expect("BLESTAT online", "+BLESTAT=1,aabbccddeeff,0,0\r\n");

  cmd("AT+STAT0");
  expect("STAT ble central", "+STAT=0,1\r\n");

  cmd("AT+BLECON001122334455");
  expect("BLECON busy", "+ERR=BUSY\r\n");

  cmd("AT+BLEDISC");
  expect("BLEDISC", "+OK\r\n");
  expect_int("BLEDISC count", central_disconnect_count, 2);
  expect_int("BLEDISC clears", g_central_connected, 0);

  /* 未就绪时 BLEREAD 报 BUSY */
  cmd("AT+BLEREAD");
  expect("BLEREAD not ready", "+ERR=BUSY\r\n");

  g_central_connected = true;
  g_central_ready = true;
  g_test_at_key_level = 0;
  cmd("AT+BLEREAD");
  expect("BLEREAD ok", "+OK\r\n");
  expect_int("BLEREAD count", central_read_count, 1);
  g_central_connected = false;
  g_central_ready = false;

  /* 主机链路上的 AT 回包必须回到主机链路 */
  g_central_connected = true;
  g_central_ready = true;
  g_test_at_key_level = 0;
  cmd_central("AT");
  expect_buffer("central AT", "ble_m", ble_m_out, "+OK\r\n");
  expect("central AT not on peripheral", "");

  /* 主机链路收到非 AT 数据时转给串口 (松开 BOOT -> 透传) */
  g_test_at_key_level = 1;
  reset_buffers();
  ldg_at_ble_central_rx((const uint8_t *)"frompeer", 8);
  expect_uart("central to uart", "frompeer");

  /* 连上但还没 ready(服务发现/写 CCCD 期间)时, 对端数据也必须转串口 ——
   * 这条判断别改回按 ready 做, 否则早期通知会被当 AT 指令执行 */
  {
    int erase_before = erase_count;
    g_central_connected = true;
    g_central_ready = false;
    g_test_at_key_level = 1;
    reset_buffers();
    ldg_at_ble_central_rx((const uint8_t *)"AT+DEFAULT\r\n", 12);
    expect_uart("central data before ready -> uart", "AT+DEFAULT\r\n");
    expect_buffer("central data before ready not AT", "ble_m", ble_m_out, "");
    expect_int("central data before ready no DEFAULT", erase_count, erase_before);
    g_central_ready = true;
  }

  /* 串口数据要同时发给 SPP / BLE / BLE 主机 */
  g_spp_online[1] = true;
  g_spp_connected = true;
  g_ble_connected = true;
  reset_buffers();
  ldg_at_uart_rx((const uint8_t *)"broadcast", 9);
  expect("broadcast to peripheral ble", "broadcast");
  expect_buffer("broadcast to central", "ble_m", ble_m_out, "broadcast");
  expect_buffer("broadcast to spp", "spp", spp_out, "broadcast");

  g_spp_online[1] = false;
  g_spp_connected = false;
  g_ble_connected = false;
  g_central_connected = false;
  g_central_ready = false;

  /* ---- BLE 分包: 半条指令必须等 \r\n ---- */

  reset_buffers();
  ldg_at_ble_rx((const uint8_t *)"AT+ENL", 6);
  expect("BLE partial no reply", "");
  ldg_at_ble_rx((const uint8_t *)"OG\r\n", 4);
  expect("BLE partial joined", "+ENLOG=1\r\n");

  /* ---- 透传: 有连接时串口数据发往蓝牙 ---- */

  g_ble_connected = true;

  reset_buffers();
  ldg_at_uart_rx((const uint8_t *)"hello", 5);
  expect("pass-through ble", "hello");
  expect_uart("pass-through uart silent", "");

  /* 非 AT 数据从 BLE 写进来时转给串口 */
  reset_buffers();
  ldg_at_ble_rx((const uint8_t *)"world", 5);
  expect_uart("ble to uart", "world");

  /* 连接状态下: 不按 BOOT → 全部透传 */
  reset_buffers();
  ldg_at_uart_rx((const uint8_t *)"AT+VERSION\r\n", 12);
  expect("connected no key: pass through", "AT+VERSION\r\n");
  expect_uart("connected no key: uart silent", "");

  /* 连接状态下按住 BOOT (低电平) → 恢复按 AT 解析 */
  g_test_at_key_level = 0;
  reset_buffers();
  ldg_at_uart_rx((const uint8_t *)"AT+VERSION\r\n", 12);
  expect_uart("connected + key: AT works", "+LDG-BT-V2.0.0\r\n");

  /* 按下 BOOT 时 AT+DISC 才能断开 */
  reset_buffers();
  ldg_at_uart_rx((const uint8_t *)"AT+DISC\r\n", 9);
  expect_uart("connected + key: DISC", "+OK\r\n");
  expect_int("connected + key: DISC ble", ble_disconnect_count, 2);

  g_test_at_key_level = 1;
  g_ble_connected = false;

  /* 未连接: 即使不按 BOOT 也按 AT 解析 */
  g_test_at_key_level = 1;
  cmd("AT+VERSION");
  expect("disconnected: AT by default", "+LDG-BT-V2.0.0\r\n");

  if (failures == 0)
  {
    printf("ALL AT TESTS PASSED\n");
    return 0;
  }

  printf("%d AT TEST(S) FAILED\n", failures);
  return 1;
}
