# ESP32-S31 双模蓝牙串口 (SPP + BLE)

用 ESP32-S31 实现 JDY-34S 双模蓝牙串口模块的行为：

- 经典蓝牙 SPP，默认名 `LDG_SPP`；BLE 广播名默认 `LDG_BLE`
- UART1 接收 AT 指令，连接后自动透传
- 串口数据同时发往所有在线的 SPP 和 BLE 对端；任一对端写入的数据从串口输出
- **既做 BLE 从机（被手机/电脑连接），也做 BLE 主机（主动连别的 BLE 从机）**
  —— 主机侧的服务/写入/通知 UUID 可配置，两端 UUID 相同即可互通
- 工作模式、蓝牙名、配对码、串口参数、UUID、自动连接地址等均可用 AT 指令修改
- 所有参数自动保存到 NVS，掉电/重启后恢复

> ESP32-C3 / ESP32-S3 / ESP32-C6 只有 BLE，没有经典蓝牙，无法实现 SPP。
> ESP32-S31 同时支持 BR/EDR 和 BLE，才能做双模。

## 依赖

| 项目 | 要求 |
| --- | --- |
| 芯片 | ESP32-S31（经典蓝牙 + BLE 双模控制器） |
| Flash | 16 MB（`CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y`） |
| UART1 | TX = GPIO21，RX = GPIO20 |
| AT/透传切换键 | BOOT = GPIO61（低电平按下），见下节 |
| ESP-IDF | v6.2 及以上（`esp32s31` 是 preview 目标） |
| 必需配置 | `CONFIG_BT_CLASSIC_ENABLED=y`、`CONFIG_BT_SPP_ENABLED=y`、`CONFIG_BTDM_CTRL_MODE_BTDM=y` |

`sdkconfig.defaults` 已经包含这些配置

## 代码结构

```text
components/ldg_bt/
├── include/ldg_bt.h      # 对外接口
├── ldg_bt.c              # 启动流程 + 蓝牙协议栈 (BTDM 双模)
├── ldg_config.c          # NVS 参数保存/加载
├── ldg_config.h          # 参数结构与波特率表
├── ldg_internal.h        # 组件内部各模块之间的接口
├── ldg_uart.c            # UART1 驱动
├── ldg_ble.c             # BLE 从机: GATT 服务 / 广播 / 连接管理
├── ldg_ble_central.c     # BLE 主机: 扫描 / 连接从机 / GATT 客户端透传
├── ldg_ble_central.h     # 从 ldg_ble.c 转发的 GAP 扫描事件
├── ldg_spp.c             # 经典蓝牙 SPP / 搜索 / 绑定表
├── ldg_at.c              # AT 指令解析与数据路由
├── Kconfig               # menuconfig: LDG SPP + BLE UART
└── test/                 # AT 解析器 / 参数校验的主机测试 (不参与固件编译)
```

## 接线

UART1 使用 **GPIO21 (TX) / GPIO20 (RX)**：

| ESP32-S31 | 对端设备 |
| --- | --- |
| GPIO21 (UART1 TX) | 对端 RX |
| GPIO20 (UART1 RX) | 对端 TX |
| GND | GND |

- UART1 默认 `9600/8N1`，可用 `AT+BAUD` / `AT+PARITY` 修改并立即生效。
- ESP32-S31 的 UART1 没有固定 IOMUX 引脚，全部走 GPIO 矩阵，所以 TX/RX 可以自由更换；
  在上表之外改引脚请在 `idf.py menuconfig` → `LDG SPP + BLE UART` 里修改。
- 默认蓝牙名同样在该菜单里改（SPP 名 / BLE 广播名）。
- 日志从 UART0（GPIO58/59）输出，与 UART1 不冲突。

### BOOT 键：AT / 透传 切换

板载 **BOOT 键 = GPIO61，低电平按下**（内部上拉，`CONFIG_LDG_BT_AT_KEY_GPIO`，填 `-1` 可关闭）。

| 状态 | 串口 / BLE / SPP 收到的数据按什么处理 |
| --- | --- |
| 未连接 | **一律当 AT 指令** |
| 已连接，**没按** BOOT | **一律透传**（不再自动识别 `AT` 开头） |
| 已连接，**按住** BOOT（低电平） | **又当 AT 指令** |

所以用法是：

```text
# 连接中想配置 / 断开
按住 BOOT 键 → 发 AT+DISC → 松开
```

- 按键状态是**实时轮询**的，不需要重启，也不需要提前切换模式。
- 因为已连接时不再自动识别 AT 开头，二进制/文本透传数据里出现 "AT" 也不会被误当指令。

## 构建与烧录

```sh
idf.py build
idf.py -p COMx flash monitor
```

### Flash 与分区表

板载 **16 MB flash**，`sdkconfig.defaults` 已经设好：

```ini
CONFIG_ESPTOOLPY_FLASHSIZE_16MB=y
CONFIG_ESPTOOLPY_FLASHSIZE="16MB"
```

双模蓝牙 + Bluedroid 的固件约 1.6 MB，工程用 [partitions.csv](./partitions.csv) 把 factory
分区放大到 4 MB，剩余空间留空（后续可加 OTA / SPIFFS）：

```text
nvs,      data, nvs,     0x9000,   0x6000,
phy_init, data, phy,     0xf000,   0x1000,
factory,  app,  factory, 0x10000,  0x400000,
```

烧录时 `--flash-size` 会自动取 sdkconfig 里的 16MB；手工用 esptool 时记得带 `--flash-size 16MB`。

## 默认参数

| 参数 | 默认值 | 对应指令 |
| --- | --- | --- |
| SPP 蓝牙名 | `LDG_SPP` | `AT+NAME` |
| BLE 广播名 | `LDG_BLE` | `AT+NAMB` |
| 工作模式 | `1`（SPP 或 BLE 单连接） | `AT+BTMODE` |
| 配对码 | `1234`（4 位，可设 6 位） | `AT+PIN` |
| 配对方式 | `0`（SSP 简单安全配对） | `AT+TYPE` |
| 串口 | `9600 / 8N1` | `AT+BAUD` / `AT+PARITY` |
| SPP 帧长 | `0`（高速，500 字节） | `AT+MTU` |
| 连接状态输出 | 开 | `AT+ENLOG` |
| 16 位服务 / 通知 / 写入 UUID | `FFE0` / `FFE1` / `FFE2` | `AT+SVR16UUID` 等 |
| 128 位服务 UUID | `E7810A71-73AE-499D-8C15-FAA9AEF0C3F2` | `AT+SVR128UUID` |
| 128 位透传特征 UUID | `BEF8D6C9-9C21-4C9E-B632-BD58C1009F9F` | `AT+TRX128UUID` |
| 主机侧服务 UUID | `FFE0` | `AT+CSRV` |
| 主机侧写入特征 UUID | `FFE2` | `AT+CWRITE` |
| 主机侧通知特征 UUID | `FFE1` | `AT+CNOTI` |

## 工作模式

| BTMODE | 连接能力 |
| --- | --- |
| 0 | 多连从机：最多 7 路 SPP + 1 路 BLE |
| 1（默认） | SPP 或 BLE 单连接；SPP 既能被连也能主动连 |
| 2 | SPP 多连主从（最多 7 路），BLE 关闭 |
| 3 | SPP 单连主从，BLE 关闭 |
| 4 | BLE 单连从机，SPP 关闭 |

`AT+BTMODE` 只保存参数，**必须 `AT+RESET` 重启后生效**（控制器模式和协议栈在启动时决定）。
单连接模式（1 / 3）下第 2 个 SPP 对端会被直接断开并打
`BTMODE=x allows 1 link, reject extra peer`，多连请用 0 或 2。

## AT 指令

命令以 `AT` 开头、`\r\n` 结尾；设置类指令把参数直接拼在命令名后，例如 `AT+BAUD8`，也兼容 `AT+BAUD=8`。
**查询**只回一行 `+KEY=value`；**设置**成功回 `+OK`（`AT+NAME` 例外，按手册回 `OK`）。
失败回 `+ERR=<代码>`：`PARAM` 参数非法、`LEN` 长度不对、`UNSUPPORTED` 不支持、
`BUSY` 忙、`BAND_FULL` 绑定表已满、`UNKNOWN` 指令错误。

| 指令 | 说明 |
| --- | --- |
| `AT` | 测试串口，返回 `+OK` |
| `AT+BTMODE` / `AT+BTMODE<n>` | 查询 / 设置工作模式（重启生效） |
| `AT+VERSION` | 查询固件版本，返回 `+LDG-BT-V2.0.0` |
| `AT+RESET` | 软复位 |
| `AT+DEFAULT` | 恢复出厂参数并重启 |
| `AT+ENLOG` / `AT+ENLOG<0\|1>` | 查询 / 设置串口状态输出 |
| `AT+BAUD` / `AT+BAUD<n>` | 查询 / 设置波特率，立即生效 |
| `AT+PARITY` / `AT+PARITY<0\|1\|2>` | 查询 / 设置校验位，立即生效 |
| `AT+PIN` / `AT+PIN<4或6位>` | 查询 / 设置 SPP 配对码 |
| `AT+TYPE` / `AT+TYPE<0\|1>` | 查询 / 设置配对方式（0=SSP，1=传统 PIN，重启生效） |
| `AT+NAME` / `AT+NAME<name>` | 查询 / 设置 SPP 蓝牙名（2-18 字节） |
| `AT+NAMB` / `AT+NAMB<name>` | 查询 / 设置 BLE 广播名（1-18 字节） |
| `AT+INQ` / `AT+SINQ` | 开始 / 停止搜索 SPP 从机，先回 `+OK`，结果以 `+DEV=` 主动上报（同一台设备只报一次），结束输出 `+SINQ` |
| `AT+CONA<12位地址>` | 主动连接 SPP 从机（先回 `+OK`，结果见 `+CONNECted`/`+DISC` 日志） |
| `AT+DELBOND<12位地址>` | 清除本机保存的该对端配对信息（link key），配对上出问题时可手动重置 |
| `AT+LADDR` | 查询本机蓝牙地址（设置不支持） |
| `AT+DISC` / `AT+DISC<槽位>` | 断开全部 / 指定槽位（0=BLE，1-7=SPP） |
| `AT+STAT` / `AT+STAT<槽位>` | 查询连接状态，`+STAT=<槽位>,<0\|1>`，槽位 0 为 BLE |
| `AT+SPPADDR<槽位>` | 查询该槽位 SPP 对端地址 |
| `AT+MTU` / `AT+MTU<0\|1>` | 查询 / 设置 SPP 帧长（0=高速 500 字节，1=兼容 120 字节） |
| `AT+BAND` / `AT+BAND<地址>` | 查询 / 设置首个自动连接地址（单连模式） |
| `AT+BANDADD<地址>` | 添加自动连接目标（最多 7 个） |
| `AT+BANDDEL<地址>` | 删除自动连接目标 |
| `AT+BANDLIST` | 列出自动连接目标，`+BANDLIST=<序号>,<地址>,<ONLINE\|OFFLINE>` |
| `AT+CLRBAND` | 清空自动连接目标 |
| `AT+SVR16UUID` / `<4位HEX>` | 查询 / 设置 16 位服务 UUID（重启生效） |
| `AT+RX16UUID` / `<4位HEX>` | 查询 / 设置 16 位通知/读取 UUID（重启生效） |
| `AT+TX16UUID` / `<4位HEX>` | 查询 / 设置 16 位写入 UUID（重启生效） |
| `AT+SVR128UUID` / `<32位HEX>` | 查询 / 设置 128 位服务 UUID（重启生效） |
| `AT+TRX128UUID` / `<32位HEX>` | 查询 / 设置 128 位透传特征 UUID（重启生效） |
| `AT+BATT` / `AT+BATT<0..100>` | 查询 / 设置电池电量（仅保存，供上层读取） |
| `AT+SLEEP` | 不支持，空闲时返回 `+ERR=UNSUPPORTED`，有连接时返回 `+ERR=BUSY` |
| `AT+KEY` | 查询 BOOT 键状态 `+KEY=<GPIO>,<电平>,<pressed\|released>`，`-1` 表示该功能未启用 |
| `AT+LOG` / `AT+LOG<0..4>` | 查询 / 设置 USB 日志级别（0 关、3 默认、4 最详细含 AT 收发与协议栈日志），运行时生效不保存 || `AT+HELP` | 输出当前参数摘要 |

#### BLE 主机（主动连接 BLE 从机）

按配置的服务/特征 UUID 完成透传。同一时刻只允许一条 BLE 链路，主从二选一。

| 指令 | 说明 |
| --- | --- |
| `AT+BLESCAN` | 开始扫描 BLE 从机（约 10 秒），先回 `+OK`，结果以 `+BLEDEV=` 主动上报（**同一设备只报一次**），结束输出 `+BLESCANEND` |
| `AT+BLESCANSTOP` | 停止扫描（先回 `+OK`） |
| `AT+BLECON<12位地址>[,<类型>]` | 连接 BLE 从机，受理后先回 `+OK`，结果用 `+BLECON=` / `+BLECON:FAIL` 上报，10 秒超时；类型省略时用扫描缓存里的地址类型，写了就按写的来；蓝牙忙 / 主机未就绪时只回 `+ERR=FAIL`（不回 `+OK`） |
| `AT+BLEDISC` | 断开 BLE 主机连接 |
| `AT+BLEREAD` | 主动读一次通知/读写特征的值（排查「从机回的收不到」、或对端只支持 read 时用），结果以 `+B...` 数据直接输出到串口 |
| `AT+BLESTAT` | 查询主机链路 `+BLESTAT=<0\|1>,<地址>,<收到通知包数>,<字节数>`（后两个用于判断从机到底有没有发数据） |
| `AT+CSRV` / `AT+CSRV128` | 查询 / 设置主机侧服务 UUID（4 位或 32 位 HEX） |
| `AT+CWRITE` / `AT+CWRITE128` | 查询 / 设置主机侧写入特征 UUID（数据发往从机） |
| `AT+CNOTI` / `AT+CNOTI128` | 查询 / 设置主机侧通知特征 UUID（收从机数据） |

`+BLEDEV=<地址>,<地址类型>,<RSSI>,<名称>`，例如：

```text
+BLEDEV=aabbccddeeff,0,-52,LDG_BLE
```

> **同一台设备只输出一次**（内部按地址去重，名字后补到时再补一行），
> 不会再出现同一条记录刷屏。
> 地址类型 `1` 表示随机地址 —— `AT+BLECON<地址>` 省略 `,<类型>` 时会自动用这里记下的类型，
> 所以 `+BLEDEV` 里的地址可以直接抄来连。
>
> 状态行（`+BLEDEV` / `+BLEREADY` / `+CONNECTED>>` 等）会先攒 **30 ms** 再整段发出，
> 这样一次 `uart_write_bytes` 形成连续字节流，串口工具按 50 ms 空闲分包时就不会把一行切成两半。

连接过程会依次输出（`AT+ENLOG=1` 时）：

```text
+BLEREADY:OK            # 找到服务/特征, 已订阅通知, 可以透传
+BLECON=aabbccddeeff    # 连接建立
+BLEREADY:FAIL          # 找不到服务或特征, 自动断开
+BLEDISC:SUCCESS        # 链路断开(主动或对端)
```

> `AT+BLESTAT` 反映链路是否建立（`+BLECON=` 后即为 1）；真正能收发数据要等
> `+BLEREADY:OK`，此前串口数据仍按 AT 指令处理，不会被吞掉。
> 反过来，**从机链路（BLE 主机连出去的那台设备）发来的数据一律转串口**，
> 只有按住 BOOT 时才当 AT 指令解析；ready 之前也一样，早期通知不会被当成指令吃掉。
> 连接建立后 8 秒内没找到匹配的服务/特征会自动断开，避免半连接挂死。
> 做主机期间会暂停 BLE 广播，断开后自动恢复。
> 修改 `AT+CSRV` 等 UUID 后需要重新执行 `AT+BLECON` 才生效。
> 连接时若正在扫描会先自动停扫描（`stop scan before connect`）；
> 地址类型未知时先用 public 试，失败自动换 random 重试一次。
>
> **收从机数据（通知）的几个要点**
>
> **最关键的一条**：IDF 的 `esp_ble_gattc_register_for_notify()` **只在本地登记，不会写对端的 CCCD**。
> 不自己写 CCCD(`0x2902`)，从机就永远不发通知 —— 这就是"能发不能收"的经典原因。
> 本工程在 `find_characteristics()` 里显式完成：
>
> ```text
> ldg_ble_c: notify char 0xFF01 handle=0x0007 props=0x1c notify
> ldg_ble_c: writing CCCD 0x0008 = 0x0001 (notify) for notify char 0x0007
> ldg_ble_c: descriptor write, handle=0x0008 status=0
> ldg_ble_c: notify enabled: CCCD 0x0008 = 0x0001 on char 0x0007
> ```
>
> - `props` 有 `notify`(0x10) 就写 `0x0001`，只有 `indicate`(0x20) 就写 `0x0002`。
> - CCCD 写成功后才 `+BLEREADY:OK`；写被拒会打 `CCCD write rejected, status=..`。
> - `notify registered locally` 只是本地登记完成，**不代表已订阅**。
> - 收到通知时**不按具体句柄过滤**（只按连接过滤）。
> - 非 AT 数据**无条件**转发到串口；进入透传前会清掉残留的半条 AT 行。
> - 单特征既写又通知的模块（JDY 常见）只填一个也能用，另一个自动复用。
> - 用 `AT+BLESTAT` 看有没有真的收到：`+BLESTAT=1,<地址>,<包数>,<字节数>`。
>   包数一直 0 = 对端没发（多半是 CCCD 没写成功）；包数在涨但串口没东西 = UART 输出问题。

#### 连接 BLE 从机示例

让两台本固件互相通信（A 做从机、B 做主机）：

```text
# B（主机）侧
AT+BLESCAN            # 找到 A 的地址, 例如 aabbccddeeff
AT+BLECONaabbccddeeff # +BLEREADY:OK 后即可透传
```

两台设备的默认 UUID 相同（服务 `FFE0`、写入 `FFE2`、通知 `FFE1`），所以不用改配置。
要连第三方 BLE 模块（比如同样使用 FFE0/FFE1/FFE2 的 JDY 模块），先按它的特征改 UUID：

```text
AT+CSRVFFE0
AT+CWRITEFFE2
AT+CNOTIFFE1
AT+BLECONaabbccddeeff
```

需要 128 位 UUID 时用 128 位指令（4 位与 32 位混用时，对应字段各自按自己的长度生效）：

```text
AT+CSRV128E7810A7173AE499D8C15FAA9AEF0C3F2
AT+CWRITE128BEF8D6C99C214C9EB632BD58C1009F9F
AT+CNOTI128BEF8D6C99C214C9EB632BD58C1009F9F
```

蓝牙地址均为 12 位十六进制字符、省略分隔符，例如 `001122334455`。

### 透传规则

- **未连接**：UART1 数据按 AT 指令解析。
- **已连接**：所有收到的数据（串口 / SPP / BLE）**一律透传**，不再自动识别 `AT` 开头：
  - 串口数据原样发往所有在线对端（SPP + BLE 从机 + BLE 主机）；
  - 对端写入的数据原样转发到 UART1。
- **按住 BOOT 键（GPIO61 低电平）时**：收到的数据重新按 AT 指令解析，回包发回原链路。
  所以要断开就「按住 BOOT → `AT+DISC`」。
- 串口输出分两类：
  - AT 回包（`+OK`、查询结果等）**立即发出**；
  - 状态行（`+BLEDEV`、`+BLEREADY`、`+CONNECTED>>`…）先攒 **30 ms** 再整段发，
    这样连续多条会合成一次 `uart_write_bytes`，串口工具按空闲分包时不会被切成半行。

## BLE 服务

| 服务 | 特征 | 属性 |
| --- | --- | --- |
| `FFE0`（可改） | `FFE1`（可改） | 读取 + 通知 |
| `FFE0` | `FFE2`（可改） | 写入 / 无响应写入 |
| 128 位服务（可改） | 128 位透传特征（可改） | 读写 + 通知 |

> 实现注意：Bluedroid 的 `esp_ble_gatts_create_attr_tab()` **一张属性表只能有一个 service**，
> 所以这两个服务各用一张独立的表（`srvc_inst_id` 0 和 1）注册，再分别 `start_service`，
> 两张表都就绪后才开始广播。把它们塞进同一张表会报
> `BT_BTC: Each service table can only created one primary service or secondary service`，
> 结果是 GATT 服务起不来、**BLE 根本不广播**。

- 手机连上后先订阅 `FFE1`（或 128 位特征）的通知，才能收到串口数据。
- 两个服务同时存在，订阅哪个都能透传。
- 只支持 16 位 UUID 互相独立的组合；三个 16 位 UUID 不能相同。
- **两个名字是独立的**：Bluedroid 把本地名分成两份存
  （`btm_cb.cfg.bredr_bd_name` / `btm_cb.cfg.ble_bd_name`，各 64 字节）：

  | 名字 | 由哪个 API 写入 | 对应 AT 指令 | 谁读它 |
  | --- | --- | --- | --- |
  | 经典蓝牙名 | `esp_bt_gap_set_device_name()` → `BT_DEVICE_TYPE_BREDR` | `AT+NAME` | 手机「蓝牙设置」、SDP/EIR、远端名称解析 |
  | BLE 名 | `esp_ble_gap_set_device_name()` → `BT_DEVICE_TYPE_BLE` | `AT+NAMB` | BLE 广播、GATT Device Name 特征（0x2A00） |

  所以 SPP 显示 `LDG_SPP`、BLE 显示 `LDG_BLE`，互不影响。
  注意：`esp_bt_gap_set_device_name()` **不会**写 BLE 那份，反之亦然；
  改完名字后必须重新下发广播数据，`ldg_ble_refresh_name()` 已同时做这两件事。
- **BLE 广播内容**（名字放在广播包里，不用等扫描响应）：

  ```text
  02 01 06                         ; Flags: LE General Discoverable, BR/EDR Not Supported
  03 03 E0 FF                      ; 16 位服务 UUID = 0xFFE0 (小端)
  0A 09 4C 44 47 5F 42 4C 45       ; Complete Local Name = "LDG_BLE"
  ```

  这样手机系统设置这类**被动扫描**也能看到名字。
- **BLE 使用独立的静态随机地址**（`CONFIG_LDG_BT_BLE_RANDOM_ADDR=y`，由蓝牙 MAC 派生，
  重启不变），所以手机里会同时出现 **两台设备**：经典蓝牙 `LDG_SPP` 和 BLE `LDG_BLE`。
  如果不需要这样，把该选项关掉即可（关掉后 BLE 与经典蓝牙共用同一地址，
  部分手机的「蓝牙设置」只会显示一个条目，需要用 BLE 调试 App 才能看到 BLE）。
  `AT+LADDR` 始终返回经典蓝牙地址。

  > 顺序很关键：随机地址必须在 `esp_ble_gatts_app_register()` **之前**下发。
  > 广播一旦启动，控制器会拒绝改地址：
  > `E BT_BTM: Advertising or scanning now, can't set randaddress`。
  > 所以 `ldg_ble_init()` 里的顺序是：注册 GATTS/GAP 回调 → `set_rand_addr()` → `app_register`。
  >
  > 字节序也容易搞错：Bluedroid 把 **`addr[0]` 当作最高字节**
  > （`btc_gap_ble.c` 用 `rand_addr[0] & 0xC0` 判断类型），
  > 所以静态随机地址要 `addr[0] |= 0xC0`。如果错置到 `addr[5]`，
  > 最高两位仍是 `00` 会被当成 NRPA，控制器随后拒绝广播参数：
  > `btm_ble_start_adv ... error code = 0x12`、`advertising start failed, status=274`。
  >
  > 双保险：地址下发失败会退回公共地址；广播连续失败 2 次也会
  > `falling back to public address`，保证 BLE 不会一直搜不到。

### BLE 主从关系

| 角色 | 用到的指令 | 说明 |
| --- | --- | --- |
| 从机（等待被连） | `AT+SVR16UUID`、`AT+RX16UUID`、`AT+TX16UUID` 等 | 本机提供 GATT 服务，手机/电脑连进来 |
| 主机（主动连出） | `AT+BLESCAN`、`AT+BLECON`、`AT+CSRV`、`AT+CWRITE`、`AT+CNOTI` | 本机作为 GATT 客户端去连别的从机 |

- 两套 UUID 互相独立：从机侧决定别人怎么连我们，主机侧决定我们去连别人。
- 同一时刻只能有一条 BLE 链路（做从机时不能再连出去，反之亦然），
  `AT+STAT0` 是两者的合并状态。
- 做主机时不广播；断开后自动恢复广播。

## 搜不到 / 连不上怎么办

1. **看启动日志**：

   ```
   ldg_spp: SPP server started, scn=1, name="LDG_SPP"
   ldg_ble: advertising: connectable, interval=160ms, name="LDG_BLE"
   ```

   - 没有 `SPP server started`：检查 `CONFIG_BT_CLASSIC_ENABLED`、`CONFIG_BT_SPP_ENABLED`、
     `CONFIG_BTDM_CTRL_MODE_BTDM` 是否都为 `y`，以及 `AT+BTMODE` 是否为 4（此时关闭经典蓝牙）。
   - 没有 `advertising`：`AT+BTMODE` 是 2 或 3 时 BLE 关闭，属正常。
   - 有 `advertising: connectable ... name_in_adv=1` 说明 BLE 广播里已经带上名字。

2. **手机只看到 `LDG_SPP`、看不到 `LDG_BLE`**：
   - 先在日志里确认有 `ldg_ble: advertising: connectable, ... name_in_adv=1`，
     以及 `ldg_ble: BLE address (static random) = xx:xx:...`。
   - 手机「蓝牙设置」只做被动扫描且会按地址合并条目，所以本工程默认给 BLE 用
     **独立的静态随机地址**，让 `LDG_SPP` 和 `LDG_BLE` 成为两条独立记录。
     如果固件是关掉该选项编译的（`CONFIG_LDG_BT_BLE_RANDOM_ADDR=n`），
     请改用 nRF Connect / LightBlue 这类 BLE App 搜索，就能看到 `LDG_BLE`。
   - 下面这几种情况 BLE 本来就不广播，属正常：`AT+BTMODE2` / `AT+BTMODE3`（只开经典蓝牙）、
     已被手机连上（只允许 1 个连接）、正在做 BLE 主机（连别的从机时暂停广播）。
   - 不确定时发 `AT+DEFAULT` 恢复默认（默认 `BTMODE=1`，SPP + BLE 都在），再重启。

3. **两条记录名字一样（都是 `LDG_SPP` 或都是 `LDG_BLE`）**：
   - 看启动日志这两行，确认固件里两个名字本来就不同：

     ```text
     ldg_bt:   classic (BR/EDR) name = "LDG_SPP"
     ldg_bt:   BLE name            = "LDG_BLE"
     ```

   - 如果日志里两个名字一样，说明之前用 `AT+NAME` / `AT+NAMB` 把其中一个改成了另一个，
     发 `AT+DEFAULT` 或分别重设：`AT+NAMELDG_SPP`、`AT+NAMBLDG_BLE`。
   - 如果日志不同但手机仍显示一样，是**手机缓存了旧名字**：在手机蓝牙列表里
     「忽略此设备 / 取消配对」→ 关开蓝牙 → 重新扫描。
     Android 会按 MAC 缓存设备名，BLE 换过地址（公共 ↔ 随机）时旧记录可能还留着。
   - 有些调试 App 在**已连接**状态下显示的是 GATT Device Name 特征值，
     想确认固件侧 BLE 名字，用 `AT+NAMB` 查询，或看日志里 `advertising: ... name="LDG_BLE"`。

4. **SPP 是经典蓝牙**：手机/电脑要连的是「经典蓝牙串口」，不是 BLE 设备。
   - Windows：先在「蓝牙和其他设备」里配对 `LDG_SPP`，配对码 `1234`（或 `AT+PIN` 设置的值），
     配对后系统会出现一个出站 COM 口，用串口助手打开即可。
   - Android：用「蓝牙串口助手」类 App，选择经典蓝牙设备 `LDG_SPP`。
   - iOS 不开放 SPP，只能用 BLE。

5. **BLE 用 GATT 客户端**：nRF Connect、LightBlue 等 App 连接 `LDG_BLE`
   并订阅 `FFE1` 的通知；系统「蓝牙设置」里点连接通常失败，这是正常的。

6. **连接数限制**：`AT+STAT` 可以看每个槽位是否在线。模式 0/1 下 SPP 满了会拒绝新连接。

7. **连不上 BLE 从机**（`AT+BLECON` 后收到 `+BLEREADY:FAIL`）：
   - 用 `AT+BLESCAN` 确认地址和地址类型（`+BLEDEV` 第二个字段），随机地址要在
     `AT+BLECON<地址>,1` 里带上 `,1`。
   - 用 nRF Connect 连上对端，确认它的服务/写入/通知 UUID，再用
     `AT+CSRV` / `AT+CWRITE` / `AT+CNOTI` 填成一样的值。
   - 对端必须支持「无响应写入」或普通写入，并允许订阅通知。

8. **`AT+CONA` 连 SPP 从机报 `Authentication fail reason 5`**：
   - 典型日志：

     ```text
     E BT_BTM: Remote Device downgraded security from SC, deleting Link Key
     E BT_BTM: btm_sec_l2cap_access_req: (initiator) remote features unknown!!sec_flags:0x80
     W BT_RFCOMM: PORT_StartCnf failed result:5
     E BT_BTC: btc_dm_auth_cmpl_evt() Authentication fail reason 5
     ```

   - 原因通常是下面三种之一，现在固件都已处理：
     1. **配对方式不匹配**（一方 SSP、一方传统 PIN）；
     2. **本机删了自己的 link key、对端还留着旧的** —— 对端继续用旧 key 加密，我们没有 →
        必然 `auth failure`。所以现在**连接前不再删 key**，只有真失败时才清一次并重连；
     3. **SSP 用了 Just Works，而对方要求 MITM** —— 现在固定 `DisplayYesNo` + 自动确认数字。
   - 仍失败时按对端设置：对端是传统 PIN 就发 `AT+TYPE1` + `AT+PIN<配对码>` 后重启；
     对端是 SSP 就发 `AT+TYPE0`。改完 `AT+RESET`。
   - 也可以手动重置配对：`AT+DELBOND<对端地址>`，然后再 `AT+CONA`。
   - `status=` 会带可读原因：`auth failure`(9)、`auth rejected`(11)、`timeout`(17)、
     `remote device down`(10)。
   - 另外注意 **`+ERR=UNKNOWN` 现在基本不会出现了**：行首杂散字节（例如串口上偶发的
     `0x03` ETX）会被直接丢弃，不会再污染下一条指令；`AT+CONA0x88b951f105fc` 这种
     带 `0x` 前缀的地址也能直接粘贴使用。

### 日志怎么看

USB 端（UART0，115200）会按步骤打点。**排查 AT 指令时把这段日志整段发出来最快定位**：

`AT+LOG` 控制我们自己的日志级别（**运行时生效，不保存**）：

| 值 | 含义 |
| --- | --- |
| 0 | 关闭 |
| 1 | 只看错误 |
| 2 | 错误 + 警告 |
| 3 | 默认：+ 关键步骤（扫描/连接/发现服务/连接状态） |
| 4 | 最详细：+ AT 收发内容、协议栈（BT_BTM/BT_HCI/BT_APPL/BT_RFCOMM/OLC/OLM 等）日志 |

```text
AT+LOG          → +LOG=3
AT+LOG4         → +OK        # 排查问题时先用 4, 复现完再 AT+LOG3 降回来
```

> 默认（3）下，控制器内部的 W 级提示会被压掉，例如建立经典蓝牙连接时的
> `W OLC: pscan rxbuflink consumed: 15-0x100-0x4000-2`。
> 这是 page scan 模块（`src/olc_pscan.c`）回收 RX buffer link 的正常提示，
> 出现在**对端（如 JDY-34S 作 SPP 主机）主动 page 我们**的时候，不是错误。
> 想看它就把 `AT+LOG` 设为 `4`。

**BLE 主机（连从机）的典型日志顺序**

```text
ldg_at : <- [UART] AT+BLESCAN
ldg_ble_c: scan start (10 s)
ldg_ble_c: scan params set, status=0
ldg_ble_c: found 08b951f105fc type=1 rssi=-22 name="JDY-34S-BLE"
ldg_ble_c: scan stop, status=0, devices=2

ldg_at : <- [UART] AT+BLECON08b951f105fc
ldg_ble_c: connecting 08b951f105fc (addr_type=random)
ldg_ble_c: link up, conn_id=0, peer=08b951f105fc
ldg_ble_c: open ok, mtu=23, searching services
ldg_ble_c: service discovery start
ldg_ble_c: service found: 16bit 0028-0031  <= target
ldg_ble_c: service discovery complete, status=0
ldg_ble_c: search done: service found, handles 0x0028-0x0031
ldg_ble_c: characteristics: write handle=0x002b, notify handle=0x002d, subscribing
ldg_ble_c: ready, write=0x002b notify=0x002d
```

出错时能直接定位到哪一步：

| 日志 | 卡在哪 |
| --- | --- |
| 没有 `scan params set` | 控制器没起来 / BTMODE 2、3 关了 BLE |
| 有 `connecting` 但没有 `link up` | 地址类型不对（`+BLEDEV` 第二列），10 秒后 `connect timeout, abort` |
| `service NOT found` | 对端没有该服务 UUID，检查 `AT+CSRV` |
| `characteristics missing` | 服务对、特征 UUID 不对，检查 `AT+CWRITE` / `AT+CNOTI` |
| `service discovery complete, status!=0` | 对端走了加密/配对，或链路已断 |
| `register for notify failed` | 通知特征不支持订阅 |

**SPP（`AT+CONA`）的典型日志顺序**

```text
ldg_at : <- [UART] AT+CONA88b951f105fc
ldg_spp: CONA 88b951f105fc: start SDP (keep existing bond)
ldg_spp: SDP result, status=0, scn_num=1
ldg_spp: SDP done: scn=1, connecting
ldg_spp: client init, status=0, sec_id=0
ldg_spp: client port open, status=0, handle=65536
ldg_spp: connected, slot=1, peer=88b951f105fc
```
若出现 `authentication failed`，看下一行是否有 `authentication failed, retry connect`（会自动重试一次）。

**通用事件日志**

| 日志 | 含义 |
| --- | --- |
| `ldg_spp: authentication success, peer name="..."` | 配对成功（CFM/数字比较已自动确认） |
| `ldg_spp: authentication failed, status=9 (auth failure)` | 配对失败，会自动删 key 重试一次 |
| `ldg_spp: remove bond ....: ESP_OK` / `... : ESP_ERR_NOT_FOUND` | 清除配对信息（`AT+DELBOND` 或失败重试时） |
| `ldg_spp: CONA ...: start SDP (keep existing bond)` | 连接开始（保留已有配对，不每次删 key） |
| `ldg_spp: connected, slot=1, peer=...` | SPP 有设备连上来 |
| `ldg_ble: central connected, conn_id=0` | BLE 从机被连上（我们做从机） |
| `ldg_ble_c: link up, ...` / `ldg_ble_c: ready, ...` | 我们连上了 BLE 从机，特征就绪 |
| `ldg_ble_c: service found: 0xFFE0 handles 0x0005-0x000a   <= target` | 发现服务（直接显示 UUID） |
| `ldg_ble_c: write char 0xFFE2 handle=0x.. props=0x..` | 写入特征 + 句柄 + 属性位 |
| `ldg_ble_c: notify char 0xFFE1 handle=0x.. props=0x12 notify` | 通知特征 + 句柄 + 属性位 |
| `ldg_ble_c: notify handle=0x.. len=N (subscribed=0x..)` | 收到从机通知（默认 INFO 级别即可见） |
| `ldg_ble_c: notify data: 31 32 33` | 通知内容（`AT+LOG4`） |
| `ldg_ble_c: notify dropped: conn_id=.. (mine=..)` | 通知来自其它连接，已丢弃 |
| `ldg_ble_c: read char handle=0x.. status=0 len=N` | `AT+BLEREAD` 的读取结果 |
| `ldg_ble_c: writing CCCD 0x.. = 0x0001 (notify) for notify char 0x..` | 正在写对端 CCCD（订阅动作） |
| `ldg_ble_c: notify enabled: CCCD 0x.. = 0x0001 on char 0x..` | 订阅成功，从机此后才会发通知 |
| `ldg_ble_c: CCCD (0x2902) not found for handle 0x..` | 该特征没有 CCCD，无法订阅 |
| `ldg_ble_c: CCCD write rejected, status=..` | 对端拒绝订阅（多半是特征/权限配错） |
| `ldg_ble_c: notify registered locally, handle=0x..` | 仅本地登记，不代表已订阅 |
| `ldg_ble_c: no notify characteristic, reuse write handle 0x..` | 模块用一个特征既写又通知，已自动复用 |
| `ldg_ble: attr table created, inst=0/1 status=0` | GATT 服务表创建成功（两张表各一条） |
| `ldg_ble: service started, handle=...` | 服务启动（两条才算齐） |
| `ldg_ble: advertising: connectable, ... name_in_adv=1` | 广播已开且名字在广播包里 |
| `ldg_ble: BLE address (static random) = ...` | 随机地址下发成功 |
| `ldg_ble: notify (%04x) enabled` | 手机订阅了通知（此时才能收到数据） |
| `ldg_ble: MTU=185` | MTU 协商结果 |
| `ldg_spp: congested` | SPP 发送拥塞 |
| `ldg_ble: advertising is not running, retrying` | 广播异常，正在自动恢复 |
| `ldg_ble_c: connect timeout, abort` | 10 秒内没连上（通常地址类型不对） |
| `ldg_spp: no free connection slot, reject` | 连接槽已满 |
| `W OLC: pscan rxbuflink consumed: N-0x..-0x..-N` | 控制器 page scan 回收 RX buffer link 的正常提示（有设备主动连我们的经典蓝牙时出现），非错误 |

`AT+ENLOG=1`（默认）时，串口还会输出 `+CONNECTED>>0x<地址>,<槽位>`、`+DISC:SUCCESS`、
`+BLEREADY:OK`、`+BLECON=`、`+BLEDISC:SUCCESS` 等状态行。

## 与 JDY-34S 的差异

- `AT+LADDR` 只能查询，不能修改（ESP32 蓝牙地址来自 eFuse/NVS 基础 MAC）。
- `AT+SLEEP` 不支持深度睡眠，返回 `+ERR=UNSUPPORTED`；需要用 ESP32 的 deep sleep 请自行加唤醒引脚。
- `AT+BATT` 只保存电量值，本模块没有电池服务，也不上报给手机。
- 没有 PWRC 引脚：改用板载 **BOOT 键（GPIO61，低电平按下）** 切换 AT / 透传，  用法与拉低 PWRC 一致；`CONFIG_LDG_BT_AT_KEY_GPIO` 可改引脚或填 `-1` 关闭。
- `AT+INQ` 的参数（搜索档位）忽略，固定搜索约 10 秒；同一台设备只输出一行（先报地址、之后补名字时最多再输出一次），不会像原始 inquiry 事件那样重复刷屏。
- 所有耗时命令（`AT+INQ`、`AT+SINQ`、`AT+BLESCAN`、`AT+BLESCANSTOP`、`AT+BLECON`、`AT+DEFAULT`）**受理后都先回 `+OK`**，耗时结果随后主动上报（`+DEV=` / `+SINQ` / `+BLEDEV=` / `+BLESCANEND` / `+BLECON=` / `+BLECON:FAIL`），这样串口工具不会因为等应答而超时。直接被拒绝时（蓝牙忙、主机未就绪）只回 `+ERR=FAIL`。
- SPP 服务使用无安全模式（`SEC_NONE`），配对由系统发起；`AT+TYPE` 决定 SSP 还是传统 PIN。SSP 模式用 **DisplayYesNo + 自动确认**：对端（JDY 类模块）常发起数字比较，收到 `ssp confirm request` 时固件自动应答「确认」。若改用 Just Works（NoInputNoOutput），会被要求 MITM 的对端拒绝，表现为 `Authentication fail reason 5`（`status=9`）。
- **连接前不删 link key**：只删本机一份而对方仍留着旧 key，对端会继续用旧 key 加密、  我们已无该 key，于是每次连接都 `Authentication fail reason 5`。现在正常连接保留配对信息；只有真失败时才自动 `remove bond` 并重连一次。需要手动重置配对时用 `AT+DELBOND<地址>`。
- `AT+NAME` 设置后立刻更新经典蓝牙设备名，但 SDP 记录里的服务名仍是启动时的名字。
- 修改 `AT+BTMODE`、`AT+TYPE`、UUID 后都需要 `AT+RESET` 才能生效。
- **JDY-34S 只能做 SPP 主机，本固件增加了 BLE 主机**（`AT+BLESCAN` / `AT+BLECON` 等），可以主动连接别的 BLE 从机并按 UUID 透传；JDY-34S 没有这组指令。
- 本固件同一时刻只支持一条 BLE 链路（从机或主机二选一）；JDY-34S 是多连从机时可同时  接 7 台 SPP + 1 台 BLE。

## 运行主机测试

测试在电脑上跑，不需要开发板。`test/stub/` 里是 ESP-IDF 头文件的最小替身。

```sh
gcc -std=gnu99 -Wall -Wextra -I components/ldg_bt/test/stub -I components/ldg_bt \
    components/ldg_bt/test/test_at.c components/ldg_bt/ldg_at.c -o test_at
./test_at

gcc -std=gnu99 -Wall -Wextra -I components/ldg_bt/test/stub -I components/ldg_bt \
    components/ldg_bt/test/test_config.c components/ldg_bt/ldg_config.c -o test_config
./test_config
```

输出 `ALL AT TESTS PASSED` / `ALL CONFIG TESTS PASSED` 表示全部通过。

## LLCOM 快捷命令

下面是本固件全部 AT 指令的 LLCOM 快捷命令表，可整段导入（全部为文本指令，`hex` 均为 `false`）：

```json
[
  {"id":1,"text":"AT","hex":false,"commit":"测试串口通信，正常应答 +OK","recvScriptPath":"","recvScriptPara":""},
  {"id":2,"text":"AT+BTMODE","hex":false,"commit":"查询工作模式，返回 +BTMODE=<0..4>","recvScriptPath":"","recvScriptPara":""},
  {"id":3,"text":"AT+BTMODE0","hex":false,"commit":"模式 0：多连从机，最多 7 路 SPP + 1 路 BLE（共 8 台主机连入），需重启生效","recvScriptPath":"", "recvScriptPara":""},
  {"id":4,"text":"AT+BTMODE1","hex":false,"commit":"模式 1：SPP 或 BLE 单连接（默认），需重启生效","recvScriptPath":"","recvScriptPara":""},
  {"id":5,"text":"AT+BTMODE2","hex":false,"commit":"模式 2：SPP 多连主从，最多 7 路，BLE 关闭，需重启生效","recvScriptPath":"","recvScriptPara":""},
  {"id":6,"text":"AT+BTMODE3","hex":false,"commit":"模式 3：SPP 单连主从，BLE 关闭，需重启生效","recvScriptPath":"","recvScriptPara":""},
  {"id":7,"text":"AT+BTMODE4","hex":false,"commit":"模式 4：BLE 单连从机，SPP 关闭，需重启生效","recvScriptPath":"","recvScriptPara":""},
  {"id":8,"text":"AT+VERSION","hex":false,"commit":"查询固件版本，返回 +LDG-BT-V2.0.0","recvScriptPath":"","recvScriptPara":""},
  {"id":9,"text":"AT+RESET","hex":false,"commit":"软复位（先回 +OK，300 ms 后重启）","recvScriptPath":"","recvScriptPara":""},
  {"id":10,"text":"AT+DEFAULT","hex":false,"commit":"恢复出厂配置（擦除 NVS）并重启","recvScriptPath":"","recvScriptPara":""},
  {"id":11,"text":"AT+ENLOG","hex":false,"commit":"查询串口状态输出开关，返回 +ENLOG=<0|1>","recvScriptPath":"","recvScriptPara":""},
  {"id":12,"text":"AT+ENLOG1","hex":false,"commit":"打开串口状态输出（默认）：开机、连接、断开提示","recvScriptPath":"","recvScriptPara":""},
  {"id":13,"text":"AT+ENLOG0","hex":false,"commit":"关闭状态输出，屏蔽开机、连接和断开提示","recvScriptPath":"","recvScriptPara":""},
  {"id":14,"text":"AT+BAUD","hex":false,"commit":"查询串口波特率，返回 +BAUD=<字符>","recvScriptPath":"","recvScriptPara":""},
  {"id":15,"text":"AT+BAUD1","hex":false,"commit":"设置波特率 1200；模块以原波特率应答 +OK 后切换，MCU 需同步切换","recvScriptPath":"","recvScriptPara":""},
  {"id":16,"text":"AT+BAUD2","hex":false,"commit":"设置波特率 2400；模块以原波特率应答 +OK 后切换，MCU 需同步切换","recvScriptPath":"","recvScriptPara":""},
  {"id":17,"text":"AT+BAUD3","hex":false,"commit":"设置波特率 4800；模块以原波特率应答 +OK 后切换，MCU 需同步切换","recvScriptPath":"","recvScriptPara":""},
  {"id":18,"text":"AT+BAUD4","hex":false,"commit":"设置波特率 9600（默认）；模块以原波特率应答 +OK 后切换，MCU 需同步切换","recvScriptPath":"", "recvScriptPara":""},
  {"id":19,"text":"AT+BAUD5","hex":false,"commit":"设置波特率 19200；模块以原波特率应答 +OK 后切换，MCU 需同步切换","recvScriptPath":"","recvScriptPara":""},
  {"id":20,"text":"AT+BAUD6","hex":false,"commit":"设置波特率 38400；模块以原波特率应答 +OK 后切换，MCU 需同步切换","recvScriptPath":"","recvScriptPara":""},
  {"id":21,"text":"AT+BAUD7","hex":false,"commit":"设置波特率 57600；模块以原波特率应答 +OK 后切换，MCU 需同步切换","recvScriptPath":"","recvScriptPara":""},
  {"id":22,"text":"AT+BAUD8","hex":false,"commit":"设置波特率 115200；模块以原波特率应答 +OK 后切换，MCU 需同步切换","recvScriptPath":"","recvScriptPara":""},
  {"id":23,"text":"AT+BAUD9","hex":false,"commit":"设置波特率 128000；模块以原波特率应答 +OK 后切换，MCU 需同步切换","recvScriptPath":"","recvScriptPara":""},
  {"id":24,"text":"AT+BAUDA","hex":false,"commit":"设置波特率 230400；模块以原波特率应答 +OK 后切换，MCU 需同步切换","recvScriptPath":"","recvScriptPara":""},
  {"id":25,"text":"AT+BAUDB","hex":false,"commit":"设置波特率 256000；模块以原波特率应答 +OK 后切换，MCU 需同步切换","recvScriptPath":"","recvScriptPara":""},
  {"id":26,"text":"AT+BAUDC","hex":false,"commit":"设置波特率 460800；模块以原波特率应答 +OK 后切换，MCU 需同步切换","recvScriptPath":"","recvScriptPara":""},
  {"id":27,"text":"AT+BAUDD","hex":false,"commit":"设置波特率 600000；模块以原波特率应答 +OK 后切换，MCU 需同步切换","recvScriptPath":"","recvScriptPara":""},
  {"id":28,"text":"AT+BAUDE","hex":false,"commit":"设置波特率 750000；模块以原波特率应答 +OK 后切换，MCU 需同步切换","recvScriptPath":"","recvScriptPara":""},
  {"id":29,"text":"AT+BAUDF","hex":false,"commit":"设置波特率 1000000；模块以原波特率应答 +OK 后切换，MCU 需同步切换","recvScriptPath":"","recvScriptPara":""},
  {"id":30,"text":"AT+BAUDG","hex":false,"commit":"设置波特率 921600；模块以原波特率应答 +OK 后切换，MCU 需同步切换","recvScriptPath":"","recvScriptPara":""},
  {"id":31,"text":"AT+PARITY","hex":false,"commit":"查询串口校验方式，返回 +PARITY=<0|1|2>（N/O/E）","recvScriptPath":"","recvScriptPara":""},
  {"id":32,"text":"AT+PARITY0","hex":false,"commit":"设置无校验 N（默认），立即生效","recvScriptPath":"","recvScriptPara":""},
  {"id":33,"text":"AT+PARITY1","hex":false,"commit":"设置奇校验 O，立即生效","recvScriptPath":"","recvScriptPara":""},
  {"id":34,"text":"AT+PARITY2","hex":false,"commit":"设置偶校验 E，立即生效","recvScriptPath":"","recvScriptPara":""},
  {"id":35,"text":"AT+PIN","hex":false,"commit":"查询 SPP 配对码，返回 +PIN=<4或6位>","recvScriptPath":"","recvScriptPara":""},
  {"id":36,"text":"AT+PIN1234","hex":false,"commit":"设置 SPP 配对码 1234（默认，4 或 6 位十进制数字）","recvScriptPath":"","recvScriptPara":""},
  {"id":37,"text":"AT+TYPE","hex":false,"commit":"查询 SPP 配对方式，返回 +TYPE=<0|1>","recvScriptPath":"","recvScriptPara":""},
  {"id":38,"text":"AT+TYPE0","hex":false,"commit":"设置简单安全配对 SSP（默认），更改后需重启","recvScriptPath":"","recvScriptPara":""},
  {"id":39,"text":"AT+TYPE1","hex":false,"commit":"设置传统 PIN 配对，更改后需重启","recvScriptPath":"","recvScriptPara":""},
  {"id":40,"text":"AT+NAMB","hex":false,"commit":"查询 BLE 广播名，返回 +NAMB=<name>","recvScriptPath":"","recvScriptPara":""},
  {"id":41,"text":"AT+NAMBLDG_BLE","hex":false,"commit":"恢复 BLE 广播名为本固件默认值 LDG_BLE（1–18 字节）","recvScriptPath":"","recvScriptPara":""},
  {"id":42,"text":"AT+NAME","hex":false,"commit":"查询 SPP 蓝牙名，返回 +NAME:<name>","recvScriptPath":"","recvScriptPara":""},
  {"id":43,"text":"AT+NAMELDG_SPP","hex":false,"commit":"恢复 SPP 蓝牙名为本固件默认值 LDG_SPP（2–18 字节）","recvScriptPath":"","recvScriptPara":""},
  {"id":44,"text":"AT+INQ","hex":false,"commit":"搜索 SPP 从机（约 10 秒，参数档位忽略）；先回 +OK，结果以 +DEV= 上报，结束输出 +SINQ","recvScriptPath":"", "recvScriptPara":""},
  {"id":45,"text":"AT+SINQ","hex":false,"commit":"停止搜索 SPP 从机（先回 +OK）","recvScriptPath":"","recvScriptPara":""},
  {"id":46,"text":"AT+CONA001122334455","hex":false,"commit":"按地址连接 SPP 从机（示例地址，替换为实际 12 位十六进制）","recvScriptPath":"", "recvScriptPara":""},
  {"id":47,"text":"AT+DELBOND001122334455","hex":false,"commit":"清除本机保存的该对端配对信息（link key），配对异常时手动重置；示例地址需替换", "recvScriptPath":"","recvScriptPara":""},
  {"id":48,"text":"AT+LADDR","hex":false,"commit":"查询本机蓝牙地址 +LADDR:<12位HEX>（不支持设置，设置回 +ERR=UNSUPPORTED）","recvScriptPath":"", "recvScriptPara":""},
  {"id":49,"text":"AT+DISC","hex":false,"commit":"断开全部连接；参数 0 断开 BLE（含 BLE 主机链路），1–7 断开对应 SPP 连接","recvScriptPath":"", "recvScriptPara":""},
  {"id":50,"text":"AT+STAT","hex":false,"commit":"查询全部连接槽状态：0 槽为 BLE、1–7 槽为 SPP，共 8 行后返回 +OK","recvScriptPath":"","recvScriptPara":""},
  {"id":51,"text":"AT+STAT0","hex":false,"commit":"查询 0 号槽（BLE 从机 + BLE 主机合并状态）连接状态","recvScriptPath":"","recvScriptPara":""},
  {"id":52,"text":"AT+STAT1","hex":false,"commit":"查询 1 号 SPP 连接槽状态","recvScriptPath":"","recvScriptPara":""},
  {"id":53,"text":"AT+STAT2","hex":false,"commit":"查询 2 号 SPP 连接槽状态","recvScriptPath":"","recvScriptPara":""},
  {"id":54,"text":"AT+STAT3","hex":false,"commit":"查询 3 号 SPP 连接槽状态","recvScriptPath":"","recvScriptPara":""},
  {"id":55,"text":"AT+STAT4","hex":false,"commit":"查询 4 号 SPP 连接槽状态","recvScriptPath":"","recvScriptPara":""},
  {"id":56,"text":"AT+STAT5","hex":false,"commit":"查询 5 号 SPP 连接槽状态","recvScriptPath":"","recvScriptPara":""},
  {"id":57,"text":"AT+STAT6","hex":false,"commit":"查询 6 号 SPP 连接槽状态","recvScriptPath":"","recvScriptPara":""},
  {"id":58,"text":"AT+STAT7","hex":false,"commit":"查询 7 号 SPP 连接槽状态","recvScriptPath":"","recvScriptPara":""},
  {"id":59,"text":"AT+SPPADDR1","hex":false,"commit":"查询 1 号 SPP 连接槽的对端地址（槽号 1–7）","recvScriptPath":"","recvScriptPara":""},
  {"id":60,"text":"AT+SPPADDR2","hex":false,"commit":"查询 2 号 SPP 连接槽的对端地址","recvScriptPath":"","recvScriptPara":""},
  {"id":61,"text":"AT+SPPADDR3","hex":false,"commit":"查询 3 号 SPP 连接槽的对端地址","recvScriptPath":"","recvScriptPara":""},
  {"id":62,"text":"AT+SPPADDR4","hex":false,"commit":"查询 4 号 SPP 连接槽的对端地址","recvScriptPath":"","recvScriptPara":""},
  {"id":63,"text":"AT+SPPADDR5","hex":false,"commit":"查询 5 号 SPP 连接槽的对端地址","recvScriptPath":"","recvScriptPara":""},
  {"id":64,"text":"AT+SPPADDR6","hex":false,"commit":"查询 6 号 SPP 连接槽的对端地址","recvScriptPath":"","recvScriptPara":""},
  {"id":65,"text":"AT+SPPADDR7","hex":false,"commit":"查询 7 号 SPP 连接槽的对端地址","recvScriptPath":"","recvScriptPara":""},
  {"id":66,"text":"AT+MTU","hex":false,"commit":"查询 SPP 兼容模式，返回 +MTU=<0|1>","recvScriptPath":"","recvScriptPara":""},
  {"id":67,"text":"AT+MTU0","hex":false,"commit":"设置高速模式，SPP 帧长上限 500 字节（默认）","recvScriptPath":"","recvScriptPara":""},
  {"id":68,"text":"AT+MTU1","hex":false,"commit":"设置兼容模式，SPP 帧长上限 120 字节","recvScriptPath":"","recvScriptPara":""},
  {"id":69,"text":"AT+BAND","hex":false,"commit":"查询首个绑定地址（单连主机）","recvScriptPath":"","recvScriptPara":""},
  {"id":70,"text":"AT+BAND001122334455","hex":false,"commit":"设置首个绑定地址（示例，上电自动连接；全 0 表示空）","recvScriptPath":"","recvScriptPara":""},
  {"id":71,"text":"AT+BANDADD001122334455","hex":false,"commit":"添加自动连接目标（模式 2，最多 7 个，列表已满返回 +ERR=BAND_FULL）","recvScriptPath":"", "recvScriptPara":""},
  {"id":72,"text":"AT+BANDDEL001122334466","hex":false,"commit":"删除自动连接目标（模式 2，按 12 位十六进制地址删除）","recvScriptPath":"", "recvScriptPara":""},
  {"id":73,"text":"AT+BANDLIST","hex":false,"commit":"查询绑定列表，每行 +BANDLIST=<序号>,<地址>,<ONLINE|OFFLINE>，空表只返回 +OK","recvScriptPath":"", "recvScriptPara":""},
  {"id":74,"text":"AT+CLRBAND","hex":false,"commit":"清除自动连接目标（模式 2 清空全部，单连主机清除首个），执行前先停止搜索","recvScriptPath":"",  "recvScriptPara":""},
  {"id":75,"text":"AT+SVR16UUID","hex":false,"commit":"查询 16 位服务 UUID，返回 +SVR16UUID=<4位HEX>","recvScriptPath":"","recvScriptPara":""},
  {"id":76,"text":"AT+SVR16UUIDFFE0","hex":false,"commit":"设置 16 位服务 UUID（默认 FFE0，4 个十六进制字符，重启生效）","recvScriptPath":"", "recvScriptPara":""},
  {"id":77,"text":"AT+RX16UUID","hex":false,"commit":"查询 16 位通知/读取特征 UUID","recvScriptPath":"","recvScriptPara":""},
  {"id":78,"text":"AT+RX16UUIDFFE1","hex":false,"commit":"设置 16 位通知/读取特征 UUID（默认 FFE1，重启生效）","recvScriptPath":"","recvScriptPara":""},
  {"id":79,"text":"AT+TX16UUID","hex":false,"commit":"查询 16 位写入特征 UUID","recvScriptPath":"","recvScriptPara":""},
  {"id":80,"text":"AT+TX16UUIDFFE2","hex":false,"commit":"设置 16 位写入特征 UUID（默认 FFE2，重启生效）","recvScriptPath":"","recvScriptPara":""},
  {"id":81,"text":"AT+SVR128UUID","hex":false,"commit":"查询 128 位服务 UUID","recvScriptPath":"","recvScriptPara":""},
  {"id":82,"text":"AT+SVR128UUIDE7810A7173AE499D8C15FAA9AEF0C3F2","hex":false,"commit":"设置 128 位服务 UUID（默认值，32 个十六进制字符无分隔符，重启生效）", "recvScriptPath":"","recvScriptPara":""},
  {"id":83,"text":"AT+TRX128UUID","hex":false,"commit":"查询 128 位透传特征 UUID","recvScriptPath":"","recvScriptPara":""},
  {"id":84,"text":"AT+TRX128UUIDBEF8D6C99C214C9EB632BD58C1009F9F","hex":false,"commit":"设置 128 位透传特征 UUID（默认值，重启生效）","recvScriptPath":"",  "recvScriptPara":""},
  {"id":85,"text":"AT+BATT","hex":false,"commit":"查询电池电量，返回 +BATT=<0..100>（仅保存值）","recvScriptPath":"","recvScriptPara":""},
  {"id":86,"text":"AT+BATT100","hex":false,"commit":"设置电量 100%（范围 0–100）；只保存，模块无电池服务，不上报手机","recvScriptPath":"","recvScriptPara":""},
  {"id":87,"text":"AT+SLEEP","hex":false,"commit":"不支持深度睡眠：空闲回 +ERR=UNSUPPORTED，有连接回 +ERR=BUSY","recvScriptPath":"","recvScriptPara":""},
  {"id":88,"text":"AT+KEY","hex":false,"commit":"查询 BOOT 键状态 +KEY=<GPIO>,<电平>,<pressed|released>，GPIO 为 -1 表示未启用","recvScriptPath":"",  "recvScriptPara":""},
  {"id":89,"text":"AT+LOG","hex":false,"commit":"查询 USB 日志级别，返回 +LOG=<0..4>（运行时生效，不保存）","recvScriptPath":"","recvScriptPara":""},
  {"id":90,"text":"AT+LOG0","hex":false,"commit":"关闭日志（运行时生效，不保存）","recvScriptPath":"","recvScriptPara":""},
  {"id":91,"text":"AT+LOG1","hex":false,"commit":"日志级别 1：只看错误","recvScriptPath":"","recvScriptPara":""},
  {"id":92,"text":"AT+LOG2","hex":false,"commit":"日志级别 2：错误 + 警告","recvScriptPath":"","recvScriptPara":""},
  {"id":93,"text":"AT+LOG3","hex":false,"commit":"日志级别 3（默认）：+ 关键步骤（扫描/连接/发现服务/连接状态）","recvScriptPath":"","recvScriptPara":""},
  {"id":94,"text":"AT+LOG4","hex":false,"commit":"日志级别 4（最详细）：+ AT 收发内容、协议栈日志；排查完记得用 AT+LOG3 降回来","recvScriptPath":"",  "recvScriptPara":""},
  {"id":95,"text":"AT+HELP","hex":false,"commit":"输出当前参数摘要（多行 +HELP=...），末尾返回 +OK","recvScriptPath":"","recvScriptPara":""},
  {"id":96,"text":"AT+BLESCAN","hex":false,"commit":"开始扫描 BLE 从机（约 10 秒），先回 +OK；结果以 +BLEDEV= 上报，结束输出 +BLESCANEND","recvScriptPath":"",  "recvScriptPara":""},
  {"id":97,"text":"AT+BLESCANSTOP","hex":false,"commit":"停止 BLE 扫描（先回 +OK）","recvScriptPath":"","recvScriptPara":""},
  {"id":98,"text":"AT+BLECON08b951f105fc","hex":false,"commit":"连接 BLE 从机（示例地址）；可加 ,0 或 ,1 指定地址类型，省略时用扫描缓存里的类型", "recvScriptPath":"","recvScriptPara":""},
  {"id":99,"text":"AT+BLEDISC","hex":false,"commit":"断开 BLE 主机连接","recvScriptPath":"","recvScriptPara":""},
  {"id":100,"text":"AT+BLEREAD","hex":false,"commit":"主动读一次通知/读写特征的值，结果以 +B... 数据直接输出到串口；未就绪回 +ERR=BUSY","recvScriptPath":"",  "recvScriptPara":""},
  {"id":101,"text":"AT+BLESTAT","hex":false,"commit":"查询 BLE 主机链路 +BLESTAT=<0|1>,<地址>,<通知包数>,<字节数>（1=已建立链路；后两项判断从机到底有没有发数据） ","recvScriptPath":"","recvScriptPara":""},
  {"id":102,"text":"AT+CSRV","hex":false,"commit":"查询主机侧服务 UUID（4 位 HEX）","recvScriptPath":"","recvScriptPara":""},
  {"id":103,"text":"AT+CSRVFFE0","hex":false,"commit":"设置主机侧服务 UUID（4 位 HEX，示例 FFE0，需与目标从机的服务 UUID 一致）","recvScriptPath":"", "recvScriptPara":""},
  {"id":104,"text":"AT+CSRV128","hex":false,"commit":"查询主机侧服务 UUID（32 位 HEX）","recvScriptPath":"","recvScriptPara":""},
  {"id":105,"text":"AT+CSRV128E7810A7173AE499D8C15FAA9AEF0C3F2","hex":false,"commit":"设置主机侧服务 UUID（32 位 HEX，与目标从机的服务 UUID 一致）",  "recvScriptPath":"","recvScriptPara":""},
  {"id":106,"text":"AT+CWRITE","hex":false,"commit":"查询主机侧写入特征 UUID（4 位 HEX；主机通过该特征向从机发送数据）","recvScriptPath":"",  "recvScriptPara":""},
  {"id":107,"text":"AT+CWRITEFFE2","hex":false,"commit":"设置主机侧写入特征 UUID（4 位 HEX，需与目标从机的写入特征一致）","recvScriptPath":"",  "recvScriptPara":""},
  {"id":108,"text":"AT+CWRITE128","hex":false,"commit":"查询主机侧写入特征 UUID（32 位 HEX）","recvScriptPath":"","recvScriptPara":""},
  {"id":109,"text":"AT+CWRITE128BEF8D6C99C214C9EB632BD58C1009F9F","hex":false,"commit":"设置主机侧写入特征 UUID（32 个十六进制字符无分隔符，示例值需与目标从机的  写入特征一致）","recvScriptPath":"","recvScriptPara":""},
  {"id":110,"text":"AT+CNOTI","hex":false,"commit":"查询主机侧通知特征 UUID（4 位 HEX；主机通过该特征接收从机数据）","recvScriptPath":"","recvScriptPara":""},
  {"id":111,"text":"AT+CNOTIFFE1","hex":false,"commit":"设置主机侧通知特征 UUID（4 位 HEX，需与目标从机的通知特征一致）","recvScriptPath":"", "recvScriptPara":""},
  {"id":112,"text":"AT+CNOTI128","hex":false,"commit":"查询主机侧通知特征 UUID（32 位 HEX）","recvScriptPath":"","recvScriptPara":""},
  {"id":113,"text":"AT+CNOTI128BEF8D6C99C214C9EB632BD58C1009F9F","hex":false,"commit":"设置主机侧通知特征 UUID（32 位 HEX）","recvScriptPath":"","recvScriptPara":""}
]
```
