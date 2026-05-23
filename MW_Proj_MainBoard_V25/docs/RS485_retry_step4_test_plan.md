# RS485 TIMEOUT 自动重发功能 Step4 静态复核与上板测试计划

## 1. 当前功能目标

当主板向 X/Z 从板发送允许重发的 RS485 命令后，如果等待应答超时，主板不立即向上层返回最终 TIMEOUT，而是：

```text
第 1 次发送 → 等待应答 → TIMEOUT
等待 200ms
第 1 次自动重发 → 等待应答 → TIMEOUT
等待 200ms
第 2 次自动重发 → 等待应答
仍失败 → 最终 ERR TIMEOUT
```

当前配置：

```c
#define RS485_RETRY_DELAY_MS      200u
#define RS485_RETRY_MAX_COUNT     2u
```

因此总尝试次数为：原始发送 1 次 + 自动重发 2 次 = 最多 3 次。

## 2. 本次静态复核结论

已确认以下关键逻辑已闭环：

1. `svc_rs485_master.c` 已增加重发延迟、最大重发次数、待重发帧缓存变量。
2. `send_request()` 在发送成功后会保存完整原始帧，后续重发复用同一帧。
3. `rs485_cmd_retryable()` 已建立命令白名单；当前查询、配置、停止、清错、`MOVE_ABS` 以及 `MOVE_REL`、`HOME`、`SHAKE`、`RUN` 等动作命令都会自动重发。
4. TIMEOUT 分支中，允许重发的命令会先进入 `s_retry_pending`，不立即 finalize 为 TIMEOUT。
5. `s_retry_due_ms` 到期后会重新发送 `s_retry_frame`，并重新进入等待应答状态。
6. 迟到应答到达时，会取消 `s_retry_pending`，避免无意义重复发送。
7. 自动状态轮询在 `s_retry_pending` 期间暂停，避免轮询插入重发流程。
8. `RS485M_IsBusy()`、`RS485M_WaitIdle()`、`RS485M_WaitResponse()` 均已把 `s_retry_pending` 计入忙状态。
9. `app_cmd.c` 中短等待已统一放宽到 `APP_RS485_WAIT_IDLE_MS = 3000u`，给 600+200+600+200+600≈2200ms 的底层自动重发链路留下更充足余量，避免上层提前报错。

## 3. 当前允许自动重发的命令

这些命令当前都会走底层自动重发。查询、配置、停止、清错类命令重复发送风险较低；`MOVE_ABS` 为绝对目标幂等；`MOVE_REL`、`HOME`、`SHAKE`、`RUN` 这类动作命令依赖从板 V7 的重复请求缓存保证同一帧重发只回放应答、不重复执行。

```text
GET_STATUS
GET_DIAG
GET_CFG
CLEAR_DIAG
SAVE_CFG
SET_ENABLE
SET_DIR
SET_MICRO
SET_MOTION
SET_HOME_MOTION
SET_FREQ
SET_RPM
SET_SLIP_DETECT
SET_POS
MOVE_ABS
MOVE_REL
HOME
SHAKE
RUN
SYNC_POS_FROM_ENCODER
TEACH_MODE
CLEAR_FAULT
STOP
ESTOP
```

## 4. 动作命令重发前提和风险边界

当前已定义并在 `rs485_cmd_retryable()` 明确列出的命令均允许自动重发。未知命令或未来新增但未加入白名单的命令默认不重发。

动作命令安全重发依赖从板重复请求缓存：

- 从板按 `ADDR + CMD + SEQ + payload_crc` 缓存最近一次有效请求和应答，缓存时间约 `3000ms`。
- 主板自动重发时复用同一原始帧，因此 `SEQ` 和 payload 不变；从板收到重复帧时只回放上次应答，不重复执行动作。
- 如果上层重新发送同一动作但生成了新的 `SEQ`，从板会把它当作新命令处理，不能依赖去重缓存。
- 如果同一 `ADDR + CMD + SEQ` 的 payload 不同，从板返回参数错误，避免旧序号误匹配新 payload。

## 5. 上板测试顺序

### 5.1 正常通信测试

先接好主板和 X/Z 从板，正常发送：

```text
XQ
ZQ
XDIAG
ZDIAG
XCFG
ZCFG
XMI8
ZMI8
XSTOP
ZSTOP
```

正常情况下不应该频繁出现 retry 日志。如果偶尔出现一次 retry，但最终返回 OK，说明自动重发机制生效。

### 5.2 故意制造 TIMEOUT 测试

方法一：短时间拔掉某一路从板 A/B 或断电。
方法二：只接主板，不接从板。

发送：

```text
XQ
ZQ
XDIAG
ZDIAG
```

应观察到类似日志：

```text
[RS485] retry schedule addr=0x10 cmd=0x01 left=2
[RS485] retry send addr=0x10 cmd=0x01 left=1
[RS485] retry schedule addr=0x10 cmd=0x01 left=1
[RS485] retry send addr=0x10 cmd=0x01 left=0
[RS485] timeout addr=0x10 cmd=0x01
ERR XQ TIMEOUT
```

注意：实际 `cmd` 数值以工程协议定义为准，不同命令会不同。

### 5.3 动作命令重发与从板去重测试

测试以下命令时，当前允许出现自动 retry 日志。测试重点是确认从板在同一 `SEQ` 的重复帧下只回放应答、不重复执行动作：

```text
XMM10
XMM-10
ZMM10
ZMM-10
XHOME
ZHOME
XSHAKE
ZSHAKE
XRUN1
ZRUN1
XRUN0
ZRUN0
```

建议测试方法：

1. 正常发送动作命令，确认只执行一次。
2. 人为制造 ACK 丢失或短时干扰，使主板触发同一帧重发。
3. 观察从板状态、位置、动作编号或实际运动，确认没有二次相对移动、二次回零启动、二次振动启动或重复 RUN 切换。

## 6. 通过标准

满足以下条件，认为本功能测试通过：

1. 白名单内命令 TIMEOUT 后会自动重发，最多重发 2 次。
2. 第二次或第三次收到 OK 后，上层不再打印最终 `ERR TIMEOUT`。
3. 从板完全不响应时，最多尝试 3 次后仍会最终报错，不会无限重发。
4. `XMM`、`XMM-`、`HOME`、`SHAKE`、`RUN` 等动作命令允许自动重发，但同一 `SEQ` 重发时从板不得重复执行动作。
5. 自动重发期间不会插入新的状态轮询导致命令顺序混乱。
6. 正常通信时，系统流程不会明显变慢。

## 7. 若测试仍频繁 TIMEOUT，应优先排查

自动重发只能提升偶发通信丢包容错，不应掩盖硬件或时序问题。若仍频繁 TIMEOUT，建议按顺序排查：

1. RS485 A/B 是否接反或接触不良。
2. 主板和从板 GND 是否共地。
3. 终端电阻是否合理，线长较短时可以先不焊死过强终端。
4. SP3485 的 DE/RE 方向切换时序是否过短。
5. 从板是否被运动任务阻塞，导致不能及时回包。
6. 主板是否在流程中连续发命令过密。
7. 波特率、电源纹波、接插件松动是否导致偶发通信错误。

## 8. 后续可选增强

从板侧重复请求缓存已经实现。后续可选增强重点建议放在可观测性和覆盖面：

1. 在诊断包中增加重复帧命中计数、payload 不一致计数，方便上板判断是否真的触发了去重。
2. 将重复缓存 TTL 与主板最大重发链路统一记录在协议文档里，后续调整其中一侧时同步修改另一侧。
3. 对动作命令建立专门上板测试脚本，记录动作编号、位置变化和 retry 日志，避免只凭肉眼判断。
