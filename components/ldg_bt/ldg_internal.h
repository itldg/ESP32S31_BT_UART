#pragma once

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#include "ldg_config.h"

typedef enum
{
  LDG_CH_UART = 0,
  LDG_CH_BLE = 1,
  LDG_CH_SPP = 2,
  LDG_CH_BLE_M = 3, /* BLE 主机 (我们连出去的从机) */
  LDG_CH_NUM = 4,
} ldg_channel_t;

/* ---------- UART ---------- */
void ldg_uart_init(void);
void ldg_uart_write(const uint8_t *data, size_t len);
/** 状态行/扫描结果: 攒一小段(30ms 空闲)后整段发出, 避免被串口工具按空闲超时分包 */
void ldg_uart_write_staged(const uint8_t *data, size_t len);
void ldg_uart_apply_config(void);

/* ---------- BLE ---------- */
/** 返回 false 表示 BLE 未启动 (当前模式关闭 BLE 或协议栈初始化失败) */
bool ldg_ble_init(void);
bool ldg_ble_connected(void);
void ldg_ble_notify(const uint8_t *data, size_t len);
void ldg_ble_refresh_name(void);
void ldg_ble_disconnect(void);
void ldg_ble_get_mac(uint8_t mac[6]);
/** 主机连接期间暂停广播, 断开后恢复 */
void ldg_ble_suspend_adv(bool suspend);

/* ---------- BLE 主机 (GATT client) ---------- */
void ldg_ble_central_init(void);
bool ldg_ble_central_connected(void);
bool ldg_ble_central_ready(void);
bool ldg_ble_central_write(const uint8_t *data, size_t len);
/** 主动读一次通知/读写特征的值 (排查「收不到」或对端只支持 read 时用) */
bool ldg_ble_central_read(void);
void ldg_ble_central_disconnect(void);
bool ldg_ble_central_addr(uint8_t addr[6]);
bool ldg_ble_central_connect(const uint8_t addr[6], uint8_t addr_type);
/** 返回扫描缓存里记录的地址类型, 未扫到过则返回 0xFF */
uint8_t ldg_ble_central_addr_type_for(const uint8_t addr[6]);
/** BOOT 键当前电平 (0=按下, -1=未启用) */
int ldg_at_key_level(void);

/* 通知统计: 判断"对端到底发没发数据" */
uint32_t ldg_ble_central_rx_packets(void);
uint32_t ldg_ble_central_rx_bytes(void);
void ldg_ble_central_scan_start(void);
void ldg_ble_central_scan_stop(void);
/** 正在扫描时先停再自动重开; 未扫描则直接开始 */
void ldg_ble_central_scan_restart(void);
bool ldg_ble_central_scanning(void);

/* ---------- SPP (经典蓝牙) ---------- */
void ldg_spp_init(void);
bool ldg_spp_connected(void);
void ldg_spp_write_all(const uint8_t *data, size_t len);
bool ldg_spp_write_slot(uint8_t slot, const uint8_t *data, size_t len);
bool ldg_spp_slot_online(uint8_t slot);
bool ldg_spp_slot_addr(uint8_t slot, uint8_t bda[6]);
void ldg_spp_disconnect_slot(uint8_t slot);
void ldg_spp_disconnect_all(void);
void ldg_spp_refresh_name(void);
void ldg_spp_inquiry_start(void);
void ldg_spp_inquiry_stop(void);
void ldg_spp_connect_addr(const uint8_t bda[6]);
/** 鉴权失败后自动重试一次挂起的连接 */
void ldg_spp_retry_pending(void);
/** 清除本机保存的对端配对信息 (link key) */
void ldg_spp_del_bond(const uint8_t bda[6]);

/* ---------- 链路聚合 ---------- */
bool ldg_link_connected(void);
void ldg_link_broadcast(const uint8_t *data, size_t len);

/* ---------- AT ---------- */
void ldg_at_init(void);
void ldg_at_uart_rx(const uint8_t *data, size_t len);
void ldg_at_ble_rx(const uint8_t *data, size_t len);
void ldg_at_spp_rx(uint8_t slot, const uint8_t *data, size_t len);
void ldg_at_ble_central_rx(const uint8_t *data, size_t len);
/** 按 AT+ENLOG 开关把状态行输出到串口 */
void ldg_at_log(const char *fmt, ...);
