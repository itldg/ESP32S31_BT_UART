#pragma once

#ifdef __cplusplus
extern "C"
{
#endif

/**
 * 启动 JDY-34S 兼容的双模蓝牙串口:
 * - 经典蓝牙 SPP (默认名 LDG_SPP) + BLE (广播名 LDG_BLE)
 * - UART1 接收 AT 指令 / 透传数据
 * - 蓝牙名、SPP 工作模式、串口参数、UUID 等均可用 AT 指令修改
 * - 所有参数保存到 NVS 并在重启后自动恢复
 */
void ldg_bt_start(void);

#ifdef __cplusplus
}
#endif
