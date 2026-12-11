#pragma once

#include <stdint.h>
#include <stdbool.h>

#define LDG_BT_VERSION "2.0.0"

/* JDY-34S: SPP 名称 2-18 字节, BLE 广播名 1-18 字节 */
#define LDG_NAME_MAX 18
#define LDG_NAME_SIZE (LDG_NAME_MAX + 1)

#define LDG_BAND_MAX 7

typedef struct
{
  uint16_t version;

  uint8_t btmode;                // 0..4, 见 AT+BTMODE
  char name_spp[LDG_NAME_SIZE];   // SPP / 经典蓝牙名
  char name_ble[LDG_NAME_SIZE];   // BLE 广播名

  uint32_t pin;                  // 配对码, 4 或 6 位十进制
  uint8_t type;                  // 0=SSP, 1=传统 PIN
  uint8_t baud;                  // 1..16, 见 ldg_baud_to_value
  uint8_t parity;                // 0=无校验, 1=奇校验, 2=偶校验
  uint8_t enlog;                 // 1=通过串口输出连接状态
  uint8_t mtu;                   // 0=高速(500 字节), 1=兼容(120 字节)
  uint8_t batt;                  // 0..100

  uint16_t uuid_svc;             // 16 位服务 UUID
  uint16_t uuid_char;            // 16 位通知/读取 UUID
  uint16_t uuid_write;           // 16 位写入 UUID
  uint8_t uuid_svc128[16];       // 128 位服务 UUID, 按用户输入顺序保存
  uint8_t uuid_trx128[16];       // 128 位透传特征 UUID

  /* 主机 (GATT client) 侧: 连接 BLE 从机时用来匹配的远端口 UUID */
  uint8_t uuid_c_svc_len;        // 2 或 16
  uint8_t uuid_c_write_len;
  uint8_t uuid_c_noti_len;
  uint16_t uuid_c_svc;
  uint16_t uuid_c_write;
  uint16_t uuid_c_noti;
  uint8_t uuid_c_svc128[16];
  uint8_t uuid_c_write128[16];
  uint8_t uuid_c_noti128[16];

  uint8_t band_count;            // 自动连接目标个数
  uint8_t band[LDG_BAND_MAX][6];  // 自动连接目标地址
} ldg_params_t;

extern ldg_params_t g_ldg;

void ldg_config_defaults(void);
void ldg_config_load(void);
void ldg_config_save(void);

/**
 * 波特率序号转实际波特率
 * @param idx 1..16, 对应 1200..921600, 其它值按 4 (9600) 处理
 */
int ldg_baud_to_value(uint8_t idx);

/** 波特率序号转单字符表示 (1-9, A-F, G) */
char ldg_baud_to_char(uint8_t idx);
