# P2 ZDT 协议 —— 简化草案（先审后写）

> **历史草案（2026-11-19）。** 当前 P2 代码已落盘，V2.0.6 8 字节兼容；USART2 暂关，电机等厂家。当前状态见 `H723_PORT_AI_HANDOFF.md`。
> **状态：草案，未写入源码。** 按 A17：你确认“确实简单了”后再落盘。
> 目标：H723 上跑通 ZDT 单机/多机/角度轮询；协议/公开 API 行为不变。

---

## 1. 现状

F407 `App/ZDT` 共约 1600 行：

| 文件 | 行数 | 主要问题 |
|---|---|---|
| `zdt_protocol.c` | 683 | 字节环 + 帧队列 + wait 三套路径；TX 再拷一次；CRLF 条件；大量状态 |
| `zdt_cmd.c` | 926 | 100 个命令函数；Multi 有 `_Send`/等 ACK 两套重复；读命令重复 |
| `zdt_angle_poll.c` | 235（含大量空行） | 4 台重复代码；可缩到 ~80 |
| `zdt_bus_test.c` | 74 | 依赖 OLED；P2 改成 DBG 串口 |

App 实际只用到一小部分：

- `ZDT_ReadVersion`、`ZDT_Enable`、`ZDT_Vel_Emm`、`ZDT_Pos_Emm`、`ZDT_Stop`、`ZDT_SyncStart`（P2.1 单机基线）
- `ZDT_MultiEnable4_Send`、`ZDT_MultiVel_EmmDiff_Send`（Actuator 四轮）
- `ZDT_AnglePoll_Init/Step/Get`（四轮位置）
- `zdt_poll_rx`、`zdt_pop_event`、`zdt_set_*`（Mission/协议）

## 2. 范围：建议只做 App 用到的子集

**选项 A（推荐）**：`zdt_cmd` 只保留上表 + `ZDT_ReadRealtimePos`/`ZDT_ReadSpeed` 两个读命令。
- `zdt_cmd.h` 从 100 个函数裁到约 10 个；类型只留 `zdt_version_t`（读版本用）。
- 代码约 220 行，App 编译不需要改。
- 以后要 PID/回零/参数，再按需加，不先写。

**选项 B**：保留 F407 全部 `zdt_cmd` API（PID/回零/参数/版本/相电阻等）。
- 用通用 helper + 薄 wrapper，约 500~600 行；类型要保留 `zdt_home_params_t`/`zdt_pid_*` 等。
- 当前 App 不用，属于“先写不用”的代码。

## 3. `zdt_protocol` 简化

### 3.1 只留一条收包路径

- `zdt_uart_on_bytes()`：只把字节压进一个 256 B 环；**不再分帧队列**。
- `zdt_poll_rx()`：按“功能码 → 固定回包长度”切帧，校验尾 0x6B；不再从环里扫第一个 0x6B（数据里出现 0x6B 会切错）。
- 一个 pending 请求 + 一个异步事件环；不再有“帧队列 + wait + 完整帧快路径”。

回包长度表（手册）：

```c
static uint8_t reply_len(uint8_t func)
{
  switch (func) {
    case 0x1F: return 7;                 /* 版本 */
    case 0x20: return 7;                 /* 相电阻/电感 */
    case 0x24: case 0x26: case 0x27:
    case 0x31: return 5;                 /* u16 读 */
    case 0x32: case 0x33: case 0x34:
    case 0x36: case 0x37: return 8;      /* s32 读 */
    case 0x35: return 6;                 /* 转速 */
    case 0x39: return 5;                 /* 温度 */
    case 0x3A: return 4;                 /* 状态 */
    case 0x3C: return 5;                 /* 回零+状态 */
    default:   return 4;                 /* 02/E2/EE/9F 状态应答 */
  }
}
```

### 3.2 核心代码（草案）

```c
static uint8_t  s_addr = 1U, s_fw = ZDT_FW_EMM, s_cs = 0x6BU, s_last_ack;
static uint8_t  s_ring[ZDT_RX_RING_SIZE];
static uint16_t s_head, s_tail;
static uint8_t  s_wait_active, s_wait_done, s_expect_addr, s_expect_func;
static uint8_t  s_wait_resp[ZDT_RX_BUF_SIZE];
static uint16_t s_wait_len;
static uint32_t s_t0, s_ok_cnt, s_nack_cnt;

static uint16_t ring_count(void) { return (uint16_t)((s_head - s_tail + ZDT_RX_RING_SIZE) % ZDT_RX_RING_SIZE); }
static uint8_t  ring_peek(uint16_t i) { return s_ring[(s_tail + i) % ZDT_RX_RING_SIZE]; }
static void     ring_drop(uint16_t n) { s_tail = (uint16_t)((s_tail + n) % ZDT_RX_RING_SIZE); }

void zdt_uart_on_bytes(const uint8_t *data, uint16_t len)
{
  if (data == NULL) return;
  for (uint16_t i = 0U; i < len; i++) {
    uint16_t next = (uint16_t)((s_head + 1U) % ZDT_RX_RING_SIZE);
    if (next == s_tail) s_tail = (uint16_t)((s_tail + 1U) % ZDT_RX_RING_SIZE); /* 满丢最旧 */
    s_ring[s_head] = data[i];
    s_head = next;
  }
}

static void handle_frame(const uint8_t *f, uint16_t len)
{
  if (len < 4U || f[len - 1U] != s_cs) return;

  /* 异步完成先处理，不能抢占同功能码的 02 应答 */
  if (len == 4U && f[2] == ZDT_ACK_DONE) {
    evt_push(f[1], f[0]);                 /* F5/FB/FD/9A → 事件环 */
    return;
  }

  if (s_wait_active) {
    if (s_expect_addr != 0U && f[0] != s_expect_addr && f[0] != s_addr) return;
    if ((f[1] & 0x7FU) == (s_expect_func & 0x7FU)) {   /* 兼容 0x80 主动上报位 */
      memcpy(s_wait_resp, f, len);
      s_wait_len = len;
      s_wait_done = 1U;
      s_last_ack = f[2];
      return;
    }
  }
}

void zdt_poll_rx(void)
{
  while (ring_count() >= 2U) {
    uint8_t func = ring_peek(1U);
    uint8_t len = reply_len(func);
    if (ring_count() < len) return;
    if (ring_peek((uint16_t)(len - 1U)) != s_cs) { ring_drop(1U); continue; }
    uint8_t f[ZDT_RX_BUF_SIZE];
    for (uint8_t i = 0U; i < len; i++) f[i] = ring_peek(i);
    ring_drop(len);
    handle_frame(f, len);
  }
}
```

### 3.3 收发

```c
zdt_status_t zdt_tx_only(const uint8_t *req, uint16_t len)
{
  if (UART1_TxReady() == 0U) return ZDT_ERR_BUSY;
  return (UART1_DMA_Send(req, len) == HAL_OK) ? ZDT_OK : ZDT_ERR_HAL;
}

zdt_status_t zdt_req_begin(const uint8_t *req, uint16_t len,
                           uint8_t expect_addr, uint8_t expect_func)
{
  if (s_wait_active) return ZDT_ERR_BUSY;
  if (UART1_TxReady() == 0U) return ZDT_ERR_BUSY;
  s_expect_addr = expect_addr;
  s_expect_func = expect_func;
  s_wait_done = 0U;
  s_wait_len = 0U;
  s_wait_active = 1U;
  s_t0 = HAL_GetTick();
  if (UART1_DMA_Send(req, len) != HAL_OK) { s_wait_active = 0U; return ZDT_ERR_HAL; }
  return ZDT_OK;
}

int zdt_req_poll(uint8_t *resp, uint16_t *rlen, uint32_t timeout_ms)
{
  if (!s_wait_active) return -1;
  zdt_poll_rx();
  if (s_wait_done) {
    if (resp && rlen) { memcpy(resp, s_wait_resp, s_wait_len); *rlen = s_wait_len; }
    s_wait_active = 0U;
    return 1;
  }
  if ((HAL_GetTick() - s_t0) > timeout_ms) { s_wait_active = 0U; return -1; }
  return 0;
}
```

> `UART1_DMA_Send()` 内部已经把数据拷到 `.dma_buf` 的 `uart1_tx_buf`，所以 ZDT 层**不再做第二个 TX 缓冲**；这是比 F407 少一层的地方。

## 4. `zdt_cmd` 简化

### 4.1 通用 helper

```c
static zdt_status_t send_status(uint8_t func, const uint8_t *data, uint8_t n)
{
  uint8_t pl[ZDT_TX_BUF_SIZE];
  pl[0] = zdt_get_addr();
  pl[1] = func;
  if (n) memcpy(&pl[2], data, n);
  return zdt_cmd_simple(pl, (uint16_t)(2U + n), func, ZDT_DEFAULT_TIMEOUT_MS);
}

static zdt_status_t read_u16(uint8_t func, uint16_t *out)
{
  uint8_t pl[2] = { zdt_get_addr(), func };
  uint8_t resp[ZDT_RX_BUF_SIZE];
  uint16_t rlen = 0U;
  zdt_status_t st = zdt_cmd_raw(pl, 2U, resp, &rlen, ZDT_DEFAULT_TIMEOUT_MS);
  if (st != ZDT_OK) return st;
  if (rlen < 5U) return ZDT_ERR_FORMAT;
  *out = zdt_get_u16_be(&resp[2]);
  return ZDT_OK;
}
```

### 4.2 保留的命令（约 10 个）

```c
zdt_status_t ZDT_Enable(uint8_t en, uint8_t sync)
{
  uint8_t d[3] = { 0xABU, en ? 1U : 0U, sync ? 1U : 0U };
  return send_status(0xF3U, d, 3U);
}

zdt_status_t ZDT_Vel_Emm(uint8_t dir, uint16_t vel_rpm, uint8_t accel, uint8_t sync)
{
  uint8_t d[5];
  d[0] = dir ? 1U : 0U;
  zdt_put_u16_be(&d[1], vel_rpm);
  d[3] = accel;
  d[4] = sync ? 1U : 0U;
  return send_status(0xF6U, d, 5U);
}

zdt_status_t ZDT_Stop(uint8_t sync)
{
  uint8_t d[2] = { 0x98U, sync ? 1U : 0U };
  return send_status(0xFEU, d, 2U);
}

zdt_status_t ZDT_Pos_Emm(uint8_t dir, uint16_t vel_rpm, uint8_t accel,
                         uint32_t pulses, uint8_t mode, uint8_t sync)
{
  uint8_t d[10];
  d[0] = dir ? 1U : 0U;
  zdt_put_u16_be(&d[1], vel_rpm);
  d[3] = accel;
  zdt_put_u32_be(&d[4], pulses);
  d[8] = mode;
  d[9] = sync ? 1U : 0U;
  return send_status(0xFDU, d, 10U);
}

zdt_status_t ZDT_SyncStart(void)
{
  uint8_t pl[3] = { 0x00U, 0xFFU, 0x66U };   /* 广播，不是本机地址 */
  return zdt_cmd_simple(pl, 3U, 0xFFU, ZDT_DEFAULT_TIMEOUT_MS);
}
```

多机：

```c
static zdt_status_t multi_send(const uint8_t *subs, uint16_t len)
{
  uint8_t frame[ZDT_TX_BUF_SIZE];
  uint16_t total = (uint16_t)(4U + len + 1U);
  frame[0] = 0x00U;
  frame[1] = 0xAAU;
  zdt_put_u16_be(&frame[2], total);
  memcpy(&frame[4], subs, len);
  zdt_frame_append_checksum(frame, (uint16_t)(4U + len));
  return zdt_tx_only(frame, total);
}

zdt_status_t ZDT_MultiEnable4_Send(uint8_t en)
{
  uint8_t subs[24];
  for (uint8_t i = 0U; i < 4U; i++) {
    uint8_t *p = &subs[i * 6U];
    p[0] = (uint8_t)(i + 1U);
    p[1] = 0xF3U; p[2] = 0xABU; p[3] = en ? 1U : 0U; p[4] = 0U;
    p[5] = zdt_get_checksum_fixed();
  }
  return multi_send(subs, 24U);
}

zdt_status_t ZDT_MultiVel_EmmDiff_Send(const uint8_t addr[4], const uint8_t dir[4],
                                       const uint16_t rpm[4], uint8_t accel)
{
  uint8_t subs[32];
  for (uint8_t i = 0U; i < 4U; i++) {
    uint16_t v = (rpm[i] > 3000U) ? 3000U : rpm[i];
    uint8_t *p = &subs[i * 8U];
    p[0] = addr[i]; p[1] = 0xF6U; p[2] = dir[i] ? 1U : 0U;
    zdt_put_u16_be(&p[3], v); p[5] = accel; p[6] = 0U;
    p[7] = zdt_get_checksum_fixed();
  }
  return multi_send(subs, 32U);
}
```

> `ZDT_MultiEnable4`/`ZDT_MultiVel_Emm4`/`ZDT_MultiVel_EmmDiff`（等 ACK 的版本）当前 App 不用，建议不写；`_Send` 是 Actuator 主路径。

## 5. `zdt_angle_poll` 简化

```c
static uint8_t s_addr[4] = { 1U, 2U, 3U, 4U };
static int32_t s_counts[4];
static uint8_t s_valid[4], s_idx, s_waiting;

void ZDT_AnglePoll_Step(void)
{
  uint8_t resp[ZDT_RX_BUF_SIZE];
  uint16_t rlen = 0U;

  if (s_waiting) {
    int pr = zdt_req_poll(resp, &rlen, 30U);
    if (pr == 0) return;
    s_waiting = 0U;
    if (pr == 1 && rlen >= 8U && resp[1] == 0x36U) {
      s_counts[s_idx] = zdt_parse_signed_u32(resp[2], zdt_get_u32_be(&resp[3]));
      s_valid[s_idx] = 1U;
    }
    s_idx = (uint8_t)((s_idx + 1U) & 3U);
    return;
  }
  if (zdt_req_is_pending()) return;

  uint8_t frame[4] = { s_addr[s_idx], 0x36U, 0U, 0U };
  uint16_t flen = zdt_frame_append_checksum(frame, 2U);
  if (zdt_req_begin(frame, flen, s_addr[s_idx], 0x36U) == ZDT_OK) s_waiting = 1U;
  else s_idx = (uint8_t)((s_idx + 1U) & 3U);
}
```

- `Init` 只拷 4 个地址 + 清 counts/valid；`Get` 只查 `valid/counts/deg`。
- 与 F407 相同：一次只挂一个请求，控制命令优先，超时 30 ms。

## 6. `zdt_bus_test` 简化

- 不再依赖 OLED；用 `DBG_Printf` 打串口。
- 流程：`ZDT_ReadVersion` → `ZDT_Enable` → `ZDT_Vel_Emm(60 RPM)` → `ZDT_Stop`；地址 2。
- 只在 `SELFTEST` 宏下调用，不塞进 `App_Loop`。

## 7. 集成点

1. P1.2 的 `HAL_UARTEx_RxEventCallback` 里加：
   ```c
   if (Size > 0U) zdt_uart_on_bytes(uart1_rx_buf, Size);
   ```
2. `App_Loop()` 里加 `zdt_poll_rx()`（处理 9F 主动上报；命令等待由 `zdt_req_poll` 自己调）。
3. `App/ZDT/` 加 4 个 `.c`；CMake 加源和 include。
4. `ZDT_AnglePoll_Step()` 由 Actuator 调；`ZDT_BusTest_Run()` 由 Selftest 宏调。
5. `zdt_cmd.h` 若选 A，裁到用到的函数；若选 B，保留全部。

## 8. 行数对比（估算）

| 文件 | F407 | 简化 |
|---|---|---|
| `zdt_protocol.c` | 683 | ~250 |
| `zdt_cmd.c` | 926 | ~240（A）/ ~570（B） |
| `zdt_angle_poll.c` | 235 | ~80 |
| `zdt_bus_test.c` | 74 | ~60 |
| 合计 | ~1600 | ~630（A）/ ~960（B） |

## 9. 测试 / 验收

- 单机（地址 2）：读版本、使能、60 RPM、位置、停止、Sync；串口打印每步 OK/FAIL。
- 多机（1..4）：`ZDT_MultiEnable4_Send`、`ZDT_MultiVel_EmmDiff_Send`；四轮方向/转速。
- 角度：`ZDT_AnglePoll_Step` 轮询 4 台；`Get` 的 counts/deg 合理；总线忙时跳过。
- 超时：不接电机，`ZDT_ReadVersion` 返回 `ZDT_ERR_TIMEOUT`，不卡死。
- 回归：P1.2 的 `UART1_*`、P1.1 的 tick、PB2 心跳不受影响。

## 10. 需要你拍板

1. **选 A 还是 B**：只做 App 用到的 ~10 个命令（推荐 A），还是保留 F407 全部 100 个 `zdt_cmd` API？
2. **回包长度表**：同意用“功能码 → 固定长度”切帧（比 F407 扫 0x6B 更稳），还是保持 F407 的扫校验和？
3. **`zdt_cmd.h` 裁剪**：选 A 时把未用函数/类型删掉；可以吗？
4. **测试硬件**：四轮 ZDT 电机现在能接 CN2/3/6/7 吗？至少地址 2 一台 + 总线自检就能先验。
