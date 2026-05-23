# MW_Proj_MotorSlave_V7 串口协议说明

本文档按当前从板 V7 代码整理，说明电机从板 RS485 二进制协议。从板不是人工 ASCII 命令口；现场调试应优先通过主板输入 `XH`、`ZQ`、`XPM585`、`ZPM30` 等 ASCII 命令，由主板转换成本协议。

主要依据：

- `Core/Inc/app/app_cmd.h`
- `Core/Src/app/app_cmd.c`
- `Core/Inc/protocol/rs485m_layout.h`
- `Core/Inc/drv/drv_stepper.h`
- `Core/Src/drv/drv_stepper.c`
- `Core/Src/usart.c`

## 1. 串口和节点地址

### 1.1 串口

| 串口 | 引脚 | RE/DE | 速率 | 协议 |
| --- | --- | --- | --- | --- |
| `USART3` | `PB10 TX` / `PB11 RX` | `PA4` | `115200 8N1` | RS485 二进制帧 |

从板使用 `USART3` 接收主板请求，发送应答前拉高 `PA4`，发送完成后拉低 `PA4` 回到接收状态。

### 1.2 节点地址

从板上电时读取 `DIP1=PA2`、`DIP2=PA3`：

```text
ADDR = (PA2 ? 0x10 : 0x00) | (PA3 ? 0x01 : 0x00)
```

拨码为 `OFF` 时读高电平，`ON` 时读低电平。

| 轴 | DIP1 | DIP2 | 地址 |
| --- | --- | --- | --- |
| X 轴 | ON | ON | `0x00` |
| Z 轴 | OFF | OFF | `0x11` |

从板只响应 `ADDR` 与自身地址完全一致的请求。地址不匹配时直接忽略，不返回错误帧。

## 2. 帧格式

当前协议包含 `SEQ` 字段，不能使用旧格式 `ADDR CMD LEN PAYLOAD CRC`。

### 2.1 请求帧

```text
AA 55 <ADDR> <CMD> <SEQ> <LEN> [<PAYLOAD...>] <CRC_LO> <CRC_HI>
```

| 字段 | 长度 | 说明 |
| --- | --- | --- |
| `AA 55` | 2 字节 | 固定帧头 |
| `<ADDR>` | 1 字节 | 节点地址，X=`0x00`，Z=`0x11` |
| `<CMD>` | 1 字节 | 请求命令码 |
| `<SEQ>` | 1 字节 | 请求序号，由主板生成 |
| `<LEN>` | 1 字节 | payload 长度，最大 `128` |
| `<PAYLOAD>` | `LEN` 字节 | 请求负载，小端序 |
| `<CRC>` | 2 字节 | Modbus CRC16，低字节在前 |

CRC 计算范围：

```text
ADDR CMD SEQ LEN PAYLOAD
```

CRC 不包含 `AA 55`，也不包含 CRC 自身。

### 2.2 应答帧

```text
AA 55 <ADDR> <RESP_CMD> <SEQ> <LEN> [<PAYLOAD...>] <CRC_LO> <CRC_HI>
```

```text
RESP_CMD = CMD | 0x80
```

要求：

- 应答必须带回请求里的同一个 `SEQ`。
- 主板用 `ADDR + RESP_CMD + SEQ` 匹配请求，避免旧应答误匹配新请求。
- 多数命令返回状态包；`GET_CFG` 返回配置包；`GET_DIAG` 返回诊断包。
- 从板会缓存最近一次有效请求的应答约 `3000ms`。若收到相同 `ADDR + CMD + SEQ` 且 payload 长度和 payload CRC 相同的重复帧，只回放上次应答，不重复执行命令；若同一 `ADDR + CMD + SEQ` 的 payload 不同，则返回 `BAD_ARG`。

## 3. 命令码总表

| 命令 | 码值 | 请求负载 | 应答负载 | 功能 |
| --- | --- | --- | --- | --- |
| `GET_STATUS` | `0x01` | 无 | 状态包 | 读取状态 |
| `SET_ENABLE` | `0x02` | `u8 enable` | 状态包 | 设置使能 |
| `SET_DIR` | `0x03` | `u8 dir` | 状态包 | 设置方向 |
| `SET_MICRO` | `0x04` | `u8 micro` | 状态包 | 设置微步 |
| `SET_MOTION` | `0x05` | 36 字节 | 状态包 | 设置普通和短行程运动参数 |
| `MOVE_REL` | `0x06` | `i32 delta_steps` | 状态包 | 相对移动 |
| `RUN` | `0x07` | `u8 run` | 状态包 | 连续运行 / 停止 |
| `HOME` | `0x08` | 无 | 状态包 | 开始回零 |
| `STOP` | `0x09` | 无 | 状态包 | 正常停止 |
| `CLEAR_FAULT` | `0x0A` | 无 | 状态包 | 清故障 |
| `SET_POS` | `0x0B` | `i32 pos_steps` | 状态包 | 设置当前位置 |
| `ESTOP` | `0x0C` | 无 | 状态包 | 急停 |
| `MOVE_ABS` | `0x0D` | `i32 target_steps` | 状态包 | 绝对移动 |
| `SYNC_POS_FROM_ENCODER` | `0x0E` | 无 | 状态包 | 用编码器同步位置 |
| `TEACH_MODE` | `0x0F` | `u8 mode` | 状态包 | 示教模式 |
| `SET_FREQ` | `0x10` | `u32 hz` | 状态包 | 设置频率 |
| `SET_RPM` | `0x11` | `u32 rpm` | 状态包 | 设置转速 |
| `SET_SLIP_DETECT` | `0x12` | `u8 enable` | 状态包 | 设置失步检测 |
| `GET_DIAG` | `0x13` | 无 | 诊断包 | 读取诊断 |
| `CLEAR_DIAG` | `0x14` | 无 | 状态包 | 清通信和电机诊断 |
| `GET_CFG` | `0x15` | 无 | 配置包 | 读取配置 |
| `SAVE_CFG` | `0x16` | 无 | 状态包 | 保存配置到 Flash；运动中返回 `BUSY` |
| `SHAKE` | `0x17` | 12 字节 | 状态包 | X 轴振动 |
| `SET_HOME_MOTION` | `0x18` | 20 字节 | 状态包 | 设置回零参数 |

## 4. 请求负载格式

基础类型：

| 类型 | 长度 | 说明 |
| --- | --- | --- |
| `u8` | 1 字节 | 无符号 8 位 |
| `u16` | 2 字节 | 无符号 16 位，小端 |
| `u32` | 4 字节 | 无符号 32 位，小端 |
| `i32` | 4 字节 | 有符号 32 位，小端 |

无负载命令格式：

```text
AA 55 <ADDR> <CMD> <SEQ> 00 <CRC_LO> <CRC_HI>
```

适用命令：

- `GET_STATUS`
- `HOME`
- `STOP`
- `CLEAR_FAULT`
- `ESTOP`
- `SYNC_POS_FROM_ENCODER`
- `GET_DIAG`
- `CLEAR_DIAG`
- `GET_CFG`
- `SAVE_CFG`

有负载命令：

| 命令 | 格式 | 参数 |
| --- | --- | --- |
| `SET_ENABLE` | `CMD=02 LEN=01 <enable:u8>` | `0=关闭`，`1=打开` |
| `SET_DIR` | `CMD=03 LEN=01 <dir:u8>` | `0` 或 `1`；运行、定位、回零、振动中返回 `BUSY` |
| `SET_MICRO` | `CMD=04 LEN=01 <micro:u8>` | 只接受真实微步值 `4/8/16/32`；运动中返回 `BUSY` |
| `SET_MOTION` | `CMD=05 LEN=24` | 9 个 `u32LE`：`cruise,start,acc,dec,short_th,short_cruise,short_start,short_acc,short_dec` |
| `MOVE_REL` | `CMD=06 LEN=04 <delta_steps:i32LE>` | 相对机械坐标增量，正数机械正向，负数机械负向 |
| `RUN` | `CMD=07 LEN=01 <run:u8>` | `0=停止`，`1=连续运行` |
| `SET_POS` | `CMD=0B LEN=04 <pos_steps:i32LE>` | 设置当前位置机械坐标 |
| `MOVE_ABS` | `CMD=0D LEN=04 <target_steps:i32LE>` | 绝对机械坐标目标 |
| `TEACH_MODE` | `CMD=0F LEN=01 <mode:u8>` | `0=退出丢弃`，`1=进入示教`，`2=退出并同步` |
| `SET_FREQ` | `CMD=10 LEN=04 <hz:u32LE>` | 设置巡航频率 |
| `SET_RPM` | `CMD=11 LEN=04 <rpm:u32LE>` | 设置转速，内部换算为频率 |
| `SET_SLIP_DETECT` | `CMD=12 LEN=01 <enable:u8>` | `0=关闭`，`1=打开` |
| `SHAKE` | `CMD=17 LEN=0C <amp_steps:u32LE><peak_hz:u32LE><duration_ms:u32LE>` | 仅 X 轴实际支持振动 |
| `SET_HOME_MOTION` | `CMD=18 LEN=14` | 5 个 `u32LE`：`release,fast,backoff,slow,timeout_ms` |

`SET_MOTION` 负载偏移：

| 偏移 | 字段 | 类型 |
| --- | --- | --- |
| `0` | `cruise_hz` | `u32` |
| `4` | `start_hz` | `u32` |
| `8` | `acc_hz_per_s` | `u32` |
| `12` | `dec_hz_per_s` | `u32` |
| `16` | `short_threshold_steps` | `u32` |
| `20` | `short_cruise_hz` | `u32` |
| `24` | `short_start_hz` | `u32` |
| `28` | `short_acc_hz_per_s` | `u32` |
| `32` | `short_dec_hz_per_s` | `u32` |

`SET_HOME_MOTION` 负载偏移：

| 偏移 | 字段 | 类型 |
| --- | --- | --- |
| `0` | `release_hz` | `u32` |
| `4` | `fast_hz` | `u32` |
| `8` | `backoff_hz` | `u32` |
| `12` | `slow_hz` | `u32` |
| `16` | `timeout_ms` | `u32` |

## 5. 结果码

应答 payload 第 0 字节通常是 `result`。

| 值 | 名称 | 含义 |
| --- | --- | --- |
| `0` | `OK` | 成功 |
| `1` | `BAD_CMD` | 未支持命令 |
| `2` | `BAD_LEN` | 负载长度错误 |
| `3` | `BAD_ARG` | 参数非法 |
| `4` | `BUSY` | 当前忙 |
| `5` | `NOT_ENABLED` | 未使能 |
| `6` | `FAULT` | 故障态 |
| `7` | `NOT_HOMED` | 未回零 |
| `8` | `NO_ENCODER_REF` | 无编码器参考 |

驱动层返回值会折叠为上述 result：

- `0 -> OK`
- `-1 -> BAD_ARG`
- `-2 -> NOT_ENABLED`
- `-3 -> BUSY`
- `-4 -> FAULT`
- `-5 -> NOT_HOMED`
- `-6 -> NO_ENCODER_REF`

## 6. 状态包

`GET_STATUS`、多数控制命令以及错误应答返回状态包。状态包 payload 固定 `60` 字节。

| 偏移 | 字段 | 类型 | 说明 |
| --- | --- | --- | --- |
| `0` | `result` | `u8` | 结果码 |
| `1` | `state` | `u8` | 电机状态 |
| `2` | `flags` | `u8` | 布尔状态位 |
| `3` | `warn` | `u8` | 告警位 |
| `4` | `micro` | `u8` | 当前真实微步值 |
| `5` | `fault` | `u8` | 故障码 |
| `6` | `encoder_status` | `u8` | 编码器状态 |
| `7` | `slip_level` | `u8` | 失步等级 |
| `8` | `slip_correction_pct` | `u8` | 失步降速修正百分比 |
| `9` | `slip_error_counts` | `u16` | 失步误差计数 |
| `11` | `encoder_raw_angle` | `u16` | AS5600 原始角度 |
| `13` | `position_steps` | `i32` | 当前机械坐标 |
| `17` | `current_freq_hz` | `u32` | 当前频率 |
| `21` | `target_freq_hz` | `u32` | 目标频率 |
| `25` | `move_remaining_steps` | `u32` | 剩余步数 |
| `29` | `last_done_steps` | `u32` | 最近一次完成步数 |
| `33` | `encoder_total_counts` | `i32` | 编码器累计计数 |
| `37` | `encoder_relative_counts` | `i32` | 编码器相对计数 |
| `41` | `manual_steps_est` | `i32` | 示教估算步数 |
| `45` | `slip_detect_enabled` | `u8` | 失步检测开关 |
| `46` | `active_motion_id` | `u32` | 当前动作编号 |
| `50` | `done_motion_id` | `u32` | 最近完成动作编号 |
| `54` | `motion_target_steps` | `i32` | 当前动作目标位置 |
| `58` | `active_motion_cmd` | `u8` | 当前动作命令码 |
| `59` | `busy_reason` | `u8` | 忙碌原因 |

### 6.1 `state`

| 值 | 状态 |
| --- | --- |
| `0x00` | `DISABLED` |
| `0x01` | `IDLE` |
| `0x02` | `CONTINUOUS` |
| `0x03` | `MOVE` |
| `0x04` | `HOMING` |
| `0x05` | `FAULT` |
| `0x06` | `SHAKE` |

### 6.2 `flags`

| 位 | 含义 |
| --- | --- |
| `0x01` | 已使能 |
| `0x02` | 当前方向为 1 |
| `0x04` | 已回零 |
| `0x08` | 示教模式 |
| `0x10` | 零位有效 |
| `0x20` | 零位原始电平 |
| `0x40` | 编码器有效 |
| `0x80` | 编码器参考有效 |

### 6.3 `warn` / `fault`

| 字段 | 值 | 含义 |
| --- | --- | --- |
| `warn` | `0x01` | 失步预警 |
| `warn` | `0x02` | 编码器异常 |
| `warn` | `0x04` | 失步 PI 降速正在生效 |
| `fault` | `0x00` | 无故障 |
| `fault` | `0x01` | 回零超时 |
| `fault` | `0x02` | 编码器失步故障 |

## 7. 配置包

`GET_CFG` 应答 payload 长度为 `68` 字节。

| 偏移 | 字段 | 类型 |
| --- | --- | --- |
| `0` | `result` | `u8` |
| `1` | `loaded_from_flash` | `u8` |
| `2` | `dirty` | `u8` |
| `3` | `dir` | `u8` |
| `4` | `micro` | `u8` |
| `5` | `slip_detect_enabled` | `u8` |
| `6` | `cruise_hz` | `u32` |
| `10` | `start_hz` | `u32` |
| `14` | `acc_hz_per_s` | `u32` |
| `18` | `dec_hz_per_s` | `u32` |
| `22` | `short_threshold_steps` | `u32` |
| `26` | `short_cruise_hz` | `u32` |
| `30` | `short_start_hz` | `u32` |
| `34` | `short_acc_hz_per_s` | `u32` |
| `38` | `short_dec_hz_per_s` | `u32` |
| `42` | `flash_addr` | `u32` |
| `46` | `save_defer_ms` | `u16` |
| `48` | `home_release_hz` | `u32` |
| `52` | `home_fast_hz` | `u32` |
| `56` | `home_backoff_hz` | `u32` |
| `60` | `home_slow_hz` | `u32` |
| `64` | `home_timeout_ms` | `u32` |

## 8. 诊断包

`GET_DIAG` 应答 payload 布局：

```text
result + rs485_diag(15*u32) + motor_diag(12*u32) + comm_last_error(9) + motor_last_error(9) + home_phase(1)
```

带 `home_phase` 时总长度为 `128` 字节。

`last_error(9)`：

| 偏移 | 字段 | 类型 |
| --- | --- | --- |
| `0` | `tick_ms` | `u32` |
| `4` | `code` | `u16` |
| `6` | `addr` | `u8` |
| `7` | `data0` | `u8` |
| `8` | `data1` | `u8` |

`home_phase`：

| 值 | 含义 |
| --- | --- |
| `0` | `IDLE` |
| `1` | `RELEASE` |
| `2` | `SEEK_FAST` |
| `3` | `BACKOFF` |
| `4` | `SEEK_SLOW` |

## 9. 运动和配置约束

- `SET_DIR`、`SET_MICRO` 在连续运行、定位、回零或振动中返回 `BUSY`。
- `SET_MICRO` 只接受 `4/8/16/32`，切换微步后从板会清除回零状态并失效编码器参考。
- `SET_MOTION` 会立即更新 RAM 运动参数；如果正在 MOVE、SHAKE 或连续运行，会重新规划当前运动参数。
- `SET_HOME_MOTION` 要求电机不在运行中，否则返回 `BUSY`。
- `MOVE_REL` 和 `MOVE_ABS` 使用从板机械坐标，不使用主板用户坐标。
- `MOVE_ABS` 的方向由 `target_steps - position_steps` 决定。
- `RUN=0` 调用正常停止，`RUN=1` 开始连续运行。
- `SAVE_CFG` 当前只保存 `micro`、`slip_detect`、`dir` 这类非速度配置；运动速度和回零速度参数是 RAM 调试参数，掉电后恢复源码默认值。`SAVE_CFG` 在连续运行、定位、回零或振动中返回 `BUSY`；后台延时保存也会等电机停止后再擦写 Flash。
- `SHAKE` 在驱动层只允许 X 轴执行，Z 轴会返回参数错误。

## 10. 示例帧

以下示例均包含完整 CRC。示例中的 `SEQ` 只是示例值；修改 `SEQ`、地址、命令或 payload 后必须重新计算 CRC。

| 功能 | 示例帧 |
| --- | --- |
| 读取 X 状态，`SEQ=01` | `AA 55 00 01 01 00 50 74` |
| 读取 Z 状态，`SEQ=01` | `AA 55 11 01 01 00 55 48` |
| Z 回零，`SEQ=02` | `AA 55 11 08 02 00 85 BA` |
| Z 停止，`SEQ=03` | `AA 55 11 09 03 00 D5 EA` |
| Z 清故障，`SEQ=04` | `AA 55 11 0A 04 00 27 DA` |
| Z 打开使能，`SEQ=05` | `AA 55 11 02 05 01 01 09 EA` |
| Z 绝对移动到 `1000` 步，`SEQ=06` | `AA 55 11 0D 06 04 E8 03 00 00 68 0D` |
| X 振动 `amp=160`、`peak=3500Hz`、`duration=3000ms`，`SEQ=07` | `AA 55 00 17 07 0C A0 00 00 00 AC 0D 00 00 B8 0B 00 00 FE BB` |

## 11. 手工调试建议

- 正常调试优先使用主板 ASCII 命令，不建议直接手发从板二进制帧。
- 直接访问从板时，必须确认节点地址、RS485 方向控制、`SEQ`、CRC16 和小端字节序。
- 每次请求建议递增 `SEQ`，便于过滤旧应答。
- 如果从板地址不匹配，不会返回错误帧，应先检查 DIP。
- 如果返回 `BAD_LEN`，优先检查 `LEN` 是否与当前命令要求一致。
- 如果返回 `BUSY`，说明从板当前处于运行、定位、回零或振动等不能接受该命令的状态。
