/*
 * ldg_config 参数加载 / 校验的主机测试 (不需要 ESP32 硬件)
 *
 * 构建并运行 (在工程根目录):
 *   gcc -std=gnu99 -Wall -Wextra -I components/ldg_bt/test/stub -I components/ldg_bt \
 *       components/ldg_bt/test/test_config.c components/ldg_bt/ldg_config.c -o test_config
 *   ./test_config
 */
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "ldg_config.h"

#include "esp_err.h"
#include "nvs.h"

/* ---------- NVS 桩: 一块 blob 模拟已保存的参数 ---------- */

static uint8_t s_blob[512];
static size_t s_blob_len;
static bool s_blob_present; /* false = 命名空间里什么都没有 (从没保存过) */
static bool s_last_save_ok;
static nvs_open_mode_t s_last_mode;

esp_err_t nvs_open(const char *name, nvs_open_mode_t open_mode, nvs_handle_t *out_handle)
{
  (void)name;
  s_last_mode = open_mode;
  *out_handle = 1;
  return ESP_OK;
}

void nvs_close(nvs_handle_t handle) { (void)handle; }

esp_err_t nvs_get_blob(nvs_handle_t handle, const char *key, void *out_value, size_t *length)
{
  (void)handle;
  (void)key;

  if (!s_blob_present)
  {
    return ESP_ERR_NVS_NOT_FOUND;
  }
  if (*length < s_blob_len)
  {
    return -1;
  }
  memcpy(out_value, s_blob, s_blob_len);
  *length = s_blob_len;
  return ESP_OK;
}

esp_err_t nvs_set_blob(nvs_handle_t handle, const char *key, const void *value, size_t length)
{
  (void)handle;
  (void)key;

  if (length > sizeof(s_blob))
  {
    return -1;
  }
  memcpy(s_blob, value, length);
  s_blob_len = length;
  s_blob_present = true;
  return ESP_OK;
}

esp_err_t nvs_commit(nvs_handle_t handle)
{
  (void)handle;
  s_last_save_ok = true;
  return ESP_OK;
}

/* ---------- 断言辅助 ---------- */

static int failures;

static void expect_int(const char *name, long got, long want)
{
  if (got != want)
  {
    printf("FAIL %-32s got=%ld want=%ld\n", name, got, want);
    failures++;
  }
}

static void expect_str(const char *name, const char *got, const char *want)
{
  if (strcmp(got, want) != 0)
  {
    printf("FAIL %-32s got=\"%s\" want=\"%s\"\n", name, got, want);
    failures++;
  }
}

static void put_blob(const void *data, size_t len)
{
  memcpy(s_blob, data, len);
  s_blob_len = len;
  s_blob_present = true;
}

/* ---------- 用例 ---------- */

/* 没保存过任何参数: 全部走默认值 */
static void test_defaults(void)
{
  s_blob_present = false;
  ldg_config_load();

  expect_int("defaults mode", g_ldg.btmode, 1);
  expect_str("defaults spp name", g_ldg.name_spp, "LDG_SPP");
  expect_str("defaults ble name", g_ldg.name_ble, "LDG_BLE");
  expect_int("defaults pin", (long)g_ldg.pin, 1234);
  expect_int("defaults baud", g_ldg.baud, 4);
  expect_int("defaults uuid svc", g_ldg.uuid_svc, 0xFFE0);
  expect_int("defaults uuid char", g_ldg.uuid_char, 0xFFE1);
  expect_int("defaults uuid write", g_ldg.uuid_write, 0xFFE2);
  expect_int("defaults load readonly", s_last_mode, NVS_READONLY);
}

/* 旧版本 / 尺寸不对的 blob: 直接回默认值, 不能把半截数据用起来 */
static void test_bad_blob(void)
{
  ldg_params_t p;

  memset(&p, 0, sizeof(p));
  p.version = 1; /* 旧版本 */
  p.btmode = 4;
  put_blob(&p, sizeof(p));
  ldg_config_load();
  expect_int("old version -> defaults", g_ldg.btmode, 1);
  expect_str("old version name", g_ldg.name_spp, "LDG_SPP");

  put_blob(&p, 10); /* 尺寸不对 */
  ldg_config_load();
  expect_int("short blob -> defaults", g_ldg.btmode, 1);
}

/* 正常保存过的参数必须原样恢复 (保存 -> 重新加载 往返) */
static void test_round_trip(void)
{
  ldg_config_defaults();
  g_ldg.btmode = 4;
  g_ldg.baud = 8;
  strcpy(g_ldg.name_spp, "MY_SPP");
  strcpy(g_ldg.name_ble, "MY_BLE");
  g_ldg.uuid_svc = 0xFFF0;
  g_ldg.uuid_char = 0xFFF1;
  g_ldg.uuid_write = 0xFFF2;

  s_last_save_ok = false;
  ldg_config_save();
  expect_int("save commits", s_last_save_ok, 1);
  expect_int("save writable", s_last_mode, NVS_READWRITE);
  expect_int("save size", (long)s_blob_len, (long)sizeof(ldg_params_t));

  memset(&g_ldg, 0, sizeof(g_ldg));
  ldg_config_load();

  expect_int("roundtrip mode", g_ldg.btmode, 4);
  expect_int("roundtrip baud", g_ldg.baud, 8);
  expect_str("roundtrip spp name", g_ldg.name_spp, "MY_SPP");
  expect_str("roundtrip ble name", g_ldg.name_ble, "MY_BLE");
  expect_int("roundtrip uuid svc", g_ldg.uuid_svc, 0xFFF0);
  expect_int("roundtrip uuid char", g_ldg.uuid_char, 0xFFF1);
  expect_int("roundtrip uuid write", g_ldg.uuid_write, 0xFFF2);
}

/* 非法字段必须被钳回安全值, 否则会带着垃圾参数启动 */
static void test_clamp(void)
{
  ldg_config_defaults();
  g_ldg.btmode = 99;
  g_ldg.pin = 12345678;
  g_ldg.type = 7;
  g_ldg.baud = 0;
  g_ldg.parity = 9;
  g_ldg.enlog = 5;
  g_ldg.mtu = 7;
  g_ldg.batt = 200;
  strcpy(g_ldg.name_spp, "x"); /* 太短 (SPP 至少 2 字节) */
  g_ldg.name_ble[0] = 0;       /* 空名字 */
  g_ldg.uuid_svc = 0xFFE1;     /* 与通知 UUID 撞车 */
  g_ldg.uuid_char = 0xFFE1;
  g_ldg.uuid_write = 0xFFE2;
  g_ldg.band_count = 99;
  g_ldg.uuid_c_svc_len = 7;

  put_blob(&g_ldg, sizeof(g_ldg));
  ldg_config_load();

  expect_int("clamp mode", g_ldg.btmode, 1);
  expect_int("clamp pin", (long)g_ldg.pin, 1234);
  expect_int("clamp type", g_ldg.type, 0);
  expect_int("clamp baud", g_ldg.baud, 4);
  expect_int("clamp parity", g_ldg.parity, 0);
  expect_int("clamp enlog", g_ldg.enlog, 1);
  expect_int("clamp mtu", g_ldg.mtu, 0);
  expect_int("clamp batt", g_ldg.batt, 100);
  expect_str("clamp spp name", g_ldg.name_spp, "LDG_SPP");
  expect_str("clamp ble name", g_ldg.name_ble, "LDG_BLE");
  expect_int("clamp uuid svc", g_ldg.uuid_svc, 0xFFE0);
  expect_int("clamp uuid char", g_ldg.uuid_char, 0xFFE1);
  expect_int("clamp uuid write", g_ldg.uuid_write, 0xFFE2);
  expect_int("clamp band count", g_ldg.band_count, LDG_BAND_MAX);
  expect_int("clamp client uuid len", g_ldg.uuid_c_svc_len, 2);
}

/* 主机侧三项 16 位 UUID 重复: 必须换回默认三元组, 否则收不到通知 */
static void test_clamp_client_uuid(void)
{
  ldg_config_defaults();
  g_ldg.uuid_c_svc = 0xFFE1;
  g_ldg.uuid_c_write = 0xFFE1;
  g_ldg.uuid_c_noti = 0xFFE1;

  put_blob(&g_ldg, sizeof(g_ldg));
  ldg_config_load();

  expect_int("client uuid svc", g_ldg.uuid_c_svc, 0xFFE0);
  expect_int("client uuid write", g_ldg.uuid_c_write, 0xFFE2);
  expect_int("client uuid noti", g_ldg.uuid_c_noti, 0xFFE1);
}

/* 波特率表: 越界的序号一律按 9600 处理 */
static void test_baud_table(void)
{
  expect_int("baud 1", ldg_baud_to_value(1), 1200);
  expect_int("baud 4", ldg_baud_to_value(4), 9600);
  expect_int("baud 8", ldg_baud_to_value(8), 115200);
  expect_int("baud F", ldg_baud_to_value(15), 1000000);
  expect_int("baud G", ldg_baud_to_value(16), 921600);
  expect_int("baud 0", ldg_baud_to_value(0), 9600);
  expect_int("baud 99", ldg_baud_to_value(99), 9600);

  expect_int("char 4", ldg_baud_to_char(4), '4');
  expect_int("char 10", ldg_baud_to_char(10), 'A');
  expect_int("char 15", ldg_baud_to_char(15), 'F');
  expect_int("char 16", ldg_baud_to_char(16), 'G');
  expect_int("char 0", ldg_baud_to_char(0), '4');
}

int main(void)
{
  test_defaults();
  test_bad_blob();
  test_round_trip();
  test_clamp();
  test_clamp_client_uuid();
  test_baud_table();

  if (failures != 0)
  {
    printf("%d CONFIG TEST(S) FAILED\n", failures);
    return 1;
  }
  printf("ALL CONFIG TESTS PASSED\n");
  return 0;
}
