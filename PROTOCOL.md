# AirCTRL RS485 气动节点通信协议说明

- **物理层**：RS485 半双工（`THVD1450DR` / `CA-IF4820HD`），默认 `500000 bps`、`8N1`、无流控（硬件 DE 控制）。
- **字节序**：所有多字节整型字段均为**小端序（Little-Endian）**。
- **主机头文件**：主控端直接包含 [airctrl_proto.h](file:///E:/Desktop/27RC/AirCTRL/Common/airctrl_proto.h)（纯 C99 头文件，零外部依赖）。

---

## 1. 帧格式

| 偏移 | 字段 | 长度 | 说明 |
| :--- | :--- | :--- | :--- |
| `0` | `SOF0` | 1B | 固定 `0xAA` |
| `1` | `SOF1` | 1B | 固定 `0x55` |
| `2` | `ver_flags` | 1B | 高 4 位：协议版本 `0x1`；低 4 位：`bit0 = NO_ACK`（单播写入免应答），`bit1 = IS_RESPONSE`（从机应答置 1） |
| `3` | `node_id` | 1B | `1 ~ 247` 单播地址；`0xFF` 广播地址 |
| `4` | `cmd` | 1B | 指令码（若从机返回错误，则为 `cmd \| 0x80`） |
| `5` | `len` | 1B | 载荷长度 `0 ~ 64` |
| `6` | `payload` | `len` B | 载荷数据 |
| `6+len` | `crc16` | 2B | Modbus CRC-16（初值 `0xFFFF`，多项式 `0xA001`），校验范围为 `ver_flags` 到 `payload` 末尾 |

**应答规则**：
- 发往广播地址 `0xFF` 的帧默认静默不回包，**例外**：`CMD_POLL_CLAIMED (0x31)` 仅由按键待认领节点回复；`CMD_ASSIGN_ID_BY_UID (0x32)` 仅由 UID 匹配成功的节点以新 ID 回复；`CMD_SCAN_UID (0x33)` 按槽位错峰回复。
- 单播帧默认返回应答；若置位 `AIRCTRL_FLAG_NO_ACK (0x01)`，从机执行后不回包。

---

## 2. 通道与位掩码映射

节点板 5 个 `XH-3P` 接口对应逻辑通道 `CH1 ~ CH5`，每口 `Pin3 = OUT1`、`Pin2 = OUT2`：

| 位序号 | 宏定义 | 物理接口 | MCU 引脚 | 驱动板输出 |
| :--- | :--- | :--- | :--- | :--- |
| `bit 0` | `AIRCTRL_CH1_OUT1` | `J1` Pin 3 | `PB9` | `OUT0 / J4` |
| `bit 1` | `AIRCTRL_CH1_OUT2` | `J1` Pin 2 | `PB8` | `OUT1 / J5` |
| `bit 2` | `AIRCTRL_CH2_OUT1` | `J8` Pin 3 | `PD0` | `OUT0 / J4` |
| `bit 3` | `AIRCTRL_CH2_OUT2` | `J8` Pin 2 | `PD1` | `OUT1 / J5` |
| `bit 4` | `AIRCTRL_CH3_OUT1` | `J10` Pin 3 | `PB14` | `OUT0 / J4` |
| `bit 5` | `AIRCTRL_CH3_OUT2` | `J10` Pin 2 | `PB13` | `OUT1 / J5` |
| `bit 6` | `AIRCTRL_CH4_OUT1` | `J11` Pin 3 | `PC7` | `OUT0 / J4` |
| `bit 7` | `AIRCTRL_CH4_OUT2` | `J11` Pin 2 | `PC6` | `OUT1 / J5` |
| `bit 8` | `AIRCTRL_CH5_OUT1` | `J12` Pin 3 | `PB12` | `OUT0 / J4` |
| `bit 9` | `AIRCTRL_CH5_OUT2` | `J12` Pin 2 | `PB11` | `OUT1 / J5` |

推荐使用宏：`AIRCTRL_OUT_BIT(ch, out)`（`ch = 1..5`, `out = 1..2`）。

---

## 3. 指令一览

### 基础与状态
| `cmd` | 名称 | 请求载荷 | 应答载荷 | 说明 |
| :--- | :--- | :--- | :--- | :--- |
| `0x01` | `CMD_PING` | 无 | `Status (16B)` | 节点心跳/状态查询 |
| `0x02` | `CMD_GET_INFO` | 无 | `Info (22B)` | 查询固件版本、UID、互锁与超时配置 |

### 气动输出控制
| `cmd` | 名称 | 请求载荷 | 应答载荷 | 说明 |
| :--- | :--- | :--- | :--- | :--- |
| `0x10` | `CMD_SET_OUTPUTS` | `mask(u16) + value(u16)` | `Status (16B)` | 仅修改 `mask` 为 1 的输出位；若某通道开启互锁且 `OUT1` 与 `OUT2` 冲突，自动防双开 |
| `0x11` | `CMD_TOGGLE_OUTPUTS` | `mask(u16)` | `Status (16B)` | 翻转指定通道输出电平（受互锁约束） |
| `0x12` | `CMD_PULSE_OUTPUT` | `mask(u16) + duration_ms(u16)` | `Status (16B)` | 导通指定输出 `duration_ms` 毫秒后自动关断；`duration_ms=0` 立即取消脉冲并关闭 |
| `0x13` | `CMD_ALL_OFF` | 无 | `Status (16B)` | 立即取消所有脉冲并关断全部 10 路输出 |

### 配置、诊断与安全
| `cmd` | 名称 | 请求载荷 | 应答载荷 | 说明 |
| :--- | :--- | :--- | :--- | :--- |
| `0x20` | `CMD_SET_CONFIG` | `save_flash(u8) + interlock_mask(u8) + timeout_ms(u16) + failsafe_mask(u16)` | `Status (16B)` | 配置 5 路互锁掩码（`bit0..4` 对应 `CH1..CH5`）、通信超时时间（`0` 为禁用）、超时安全输出掩码 |
| `0x21` | `CMD_SET_ID` | `new_id(u8) + save_flash(u8)` | `Status (16B)` | 单播修改节点 ID（`1..247`），应答包使用新 `node_id` 返回 |
| `0x22` | `CMD_IDENTIFY` | `duration_ms(u16)` | `Status (16B)` | 让节点 `PB5` LED 快闪定位一段时间（`0` 停止） |
| `0x23` | `CMD_CLEAR_FAULTS` | 无 | `Status (16B)` | 清零累计错误计数与历史超时标志 |

### 广播配置与按键认领 ID
| `cmd` | 名称 | 目标 | 请求载荷 | 应答载荷 | 说明 |
| :--- | :--- | :--- | :--- | :--- | :--- |
| `0x30` | `CMD_CLAIM_MODE` | `0xFF` | `enable(u8) + auto_exit_s(u16)` | 无 | 开启/关闭全总线认领等待模式（`auto_exit_s=0` 默认 30s） |
| `0x31` | `CMD_POLL_CLAIMED` | `0xFF` | 无 | `UID(12B) + current_id(u8)` | 仅已短按 `SW3` 的节点回复，上报唯一 96-bit UID |
| `0x32` | `CMD_ASSIGN_ID_BY_UID` | `0xFF` | `UID(12B) + new_id(u8) + save_flash(u8)` | `Status (16B)` | 匹配 `UID` 成功后赋新 ID 并退出认领，用新 ID 回复 ACK |
| `0x33` | `CMD_SCAN_UID` | `0xFF` | `slot_count(u8) + slot_ms(u8)` | `UID(12B) + current_id(u8)` | 辅助总线扫描：节点按 UID 哈希槽位延时上报 |

---

## 4. 应答载荷字节定义

### `Status` 动态状态包（16 Bytes）

| 偏移 | 字段 | 类型 | 说明 |
| :--- | :--- | :--- | :--- |
| `0` | `node_id` | `uint8_t` | 当前节点 ID |
| `1` | `state` | `uint8_t` | `0=RUN`, `1=COMMS_TIMEOUT`, `2=CLAIM_WAIT`, `3=CLAIM_PENDING`, `4=LOCAL_ID_EDIT` |
| `2` | `actual_out_mask` | `uint16_t` | 10 路实际输出状态（含脉冲自动关断后的实时状态） |
| `4` | `pulse_active_mask` | `uint16_t` | 正在执行定时脉冲的通道掩码 |
| `6` | `fault_flags` | `uint16_t` | `bit0=当前超时`, `bit1=曾超时(自愈后保留至CLEAR)`, `bit2=UART错误`, `bit3=互锁截断`, `bit4=Flash错误` |
| `8` | `rx_err_cnt` | `uint16_t` | 累计 UART/CRC 错包数 |
| `10` | `timeout_cnt` | `uint16_t` | 累计进入超时保护的次数 |
| `12` | `uptime_ms` | `uint32_t` | 节点上电运行毫秒数 |

### `Info` 节点信息包（22 Bytes）

| 偏移 | 字段 | 类型 | 说明 |
| :--- | :--- | :--- | :--- |
| `0` | `proto_ver` | `uint8_t` | 协议版本（`1`） |
| `1` | `fw_major` | `uint8_t` | 固件主版本号 |
| `2` | `fw_minor` | `uint8_t` | 固件次版本号 |
| `3` | `node_id` | `uint8_t` | 当前节点 ID |
| `4` | `interlock_mask` | `uint8_t` | 5 位通道互锁掩码（`bit0..4` 对应 `CH1..CH5`） |
| `5` | `reserved` | `uint8_t` | 保留字节（固定 `0`） |
| `6` | `timeout_ms` | `uint16_t` | 通信超时时间（ms，`0` 表示关闭） |
| `8` | `failsafe_mask` | `uint16_t` | 超时安全输出掩码（`bit0..9`） |
| `10` | `uid` | `uint8_t[12]` | STM32 出厂 96-bit 唯一 ID |

### `UID Report` 上报包（13 Bytes，`0x31` / `0x33`）

| 偏移 | 字段 | 类型 | 说明 |
| :--- | :--- | :--- | :--- |
| `0` | `uid` | `uint8_t[12]` | STM32 96-bit 唯一 ID |
| `12` | `current_id` | `uint8_t` | 该节点当前生效的节点 ID |

> 说明：`CMD_SCAN_UID (0x33)` 中若 `slot_count=0` 默认 `16`、`slot_ms=0` 默认 `4 ms`，节点按 `slot = crc16(uid, 12) % slot_count` 计算自身延时槽位。

### 错误应答包（`cmd | 0x80`，2 Bytes）

| 偏移 | 字段 | 类型 | 说明 |
| :--- | :--- | :--- | :--- |
| `0` | `orig_cmd` | `uint8_t` | 触发错误的原始指令码 |
| `1` | `err_code` | `uint8_t` | `0x01=UNKNOWN_CMD`, `0x02=BAD_LEN`, `0x03=BAD_PARAM`, `0x04=FLASH_FAIL` |

---

## 5. 主机端 C 接入示例

```c
#include "airctrl_proto.h"

static airctrl_parser_t g_rx_parser;

void example_init(void) {
    airctrl_parser_init(&g_rx_parser);
}

void example_control_node1(void) {
    uint8_t tx_buf[AIRCTRL_MAX_FRAME_LEN];

    /* 1. 打开 CH1.OUT1 (夹爪合), 关闭 CH1.OUT2 */
    uint16_t mask = AIRCTRL_CH1_OUT1 | AIRCTRL_CH1_OUT2;
    uint16_t val  = AIRCTRL_CH1_OUT1;
    size_t n = airctrl_encode_set_outputs(tx_buf, sizeof(tx_buf), 1, false, mask, val);
    rs485_send(tx_buf, n);

    /* 2. 让 CH2.OUT2 (破真空电磁阀) 导通 80ms 后节点自动关闭 */
    n = airctrl_encode_pulse(tx_buf, sizeof(tx_buf), 1, false, AIRCTRL_CH2_OUT2, 80);
    rs485_send(tx_buf, n);

    /* 3. 主控端多节点按 ID 顺次跑流水灯（例如每 200ms 切一个节点） */
    static const uint8_t node_ids[] = {1, 2, 3};
    static size_t step = 0;
    n = airctrl_encode_waterfall_step(tx_buf, sizeof(tx_buf), node_ids, 3, step++, 200);
    rs485_send(tx_buf, n);
}

/* 在主机 485 接收回调/轮询中逐字节喂入解包 */
void example_on_rx_bytes(const uint8_t *rx_data, size_t rx_len) {
    airctrl_frame_t frame;
    for (size_t i = 0; i < rx_len; ++i) {
        if (airctrl_parser_feed(&g_rx_parser, rx_data[i], &frame)) {
            if ((frame.flags & AIRCTRL_FLAG_RESPONSE) == 0U) {
                continue;
            }
            if ((frame.cmd & AIRCTRL_CMD_ERR_FLAG) != 0U) {
                /* frame.payload[0]=orig_cmd, frame.payload[1]=err_code */
                continue;
            }
            airctrl_status_t st;
            if (airctrl_decode_status(&frame, &st)) {
                /* 读取 st.actual_out_mask / st.fault_flags / st.uptime_ms 等 */
            }
        }
    }
}
```
