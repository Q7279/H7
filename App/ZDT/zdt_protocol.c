/**
 * @file zdt_protocol.c
 * @brief ZDT 自由协议：单字节环 + 固定回包长度切帧 + 单 pending 请求
 *
 * 与 F407 行为对齐；简化点：
 *  - 只保留一个字节环，不再有帧队列；
 *  - 按功能码固定回包长度切帧，不再扫第一个 0x6B；
 *  - TX 直接走 UART1_DMA_Send()（它已拷贝到 .dma_buf），ZDT 层不再留第二份 TX 缓冲。
 */
#include "zdt_protocol.h"
#include "usart.h"

#include <string.h>

#define ZDT_EVT_Q_SIZE 8U

typedef struct
{
  zdt_async_evt_t evt;
  uint8_t addr;
  uint8_t func;
} zdt_evt_slot_t;

static uint8_t s_addr = ZDT_DEFAULT_ADDR;
static uint8_t s_fw = ZDT_FW_EMM;
static uint8_t s_cs = ZDT_DEFAULT_CHECKSUM;
static uint8_t s_last_ack;

static uint8_t  s_ring[ZDT_RX_RING_SIZE];
static uint16_t s_head;
static uint16_t s_tail;

static uint8_t  s_wait_active;
static uint8_t  s_wait_done;
static uint8_t  s_expect_addr;
static uint8_t  s_expect_func;
static uint8_t  s_wait_resp[ZDT_RX_BUF_SIZE];
static uint16_t s_wait_len;
static uint32_t s_t0;

static uint32_t s_ok_cnt;
static uint32_t s_nack_cnt;

static zdt_event_cb_t s_evt_cb;
static zdt_evt_slot_t s_evt_q[ZDT_EVT_Q_SIZE];
static uint8_t s_evt_r;
static uint8_t s_evt_w;

/* ===================== 基础 ===================== */

void zdt_set_addr(uint8_t addr) { s_addr = addr; }
uint8_t zdt_get_addr(void) { return s_addr; }

void zdt_set_firmware(zdt_fw_t fw) { s_fw = (uint8_t)fw; }
zdt_fw_t zdt_get_firmware(void) { return (zdt_fw_t)s_fw; }

void zdt_set_checksum_fixed(uint8_t c) { s_cs = c; }
uint8_t zdt_get_checksum_fixed(void) { return s_cs; }

uint8_t zdt_get_last_ack(void) { return s_last_ack; }

void zdt_put_u16_be(uint8_t *buf, uint16_t v)
{
  buf[0] = (uint8_t)(v >> 8);
  buf[1] = (uint8_t)v;
}

void zdt_put_u32_be(uint8_t *buf, uint32_t v)
{
  buf[0] = (uint8_t)(v >> 24);
  buf[1] = (uint8_t)(v >> 16);
  buf[2] = (uint8_t)(v >> 8);
  buf[3] = (uint8_t)v;
}

uint16_t zdt_get_u16_be(const uint8_t *buf)
{
  return (uint16_t)(((uint16_t)buf[0] << 8) | buf[1]);
}

uint32_t zdt_get_u32_be(const uint8_t *buf)
{
  return ((uint32_t)buf[0] << 24) | ((uint32_t)buf[1] << 16) |
         ((uint32_t)buf[2] << 8) | buf[3];
}

int32_t zdt_parse_signed_u32(uint8_t sign, uint32_t mag)
{
  return sign ? -(int32_t)mag : (int32_t)mag;
}

int16_t zdt_parse_signed_u16(uint8_t sign, uint16_t mag)
{
  return sign ? -(int16_t)mag : (int16_t)mag;
}

uint16_t zdt_frame_append_checksum(uint8_t *frame, uint16_t len_without_cs)
{
  frame[len_without_cs] = s_cs;
  return (uint16_t)(len_without_cs + 1U);
}

/* ===================== 收包环 ===================== */

static uint16_t ring_count(void)
{
  return (uint16_t)((s_head - s_tail + ZDT_RX_RING_SIZE) % ZDT_RX_RING_SIZE);
}

static uint8_t ring_peek(uint16_t offset)
{
  return s_ring[(s_tail + offset) % ZDT_RX_RING_SIZE];
}

static void ring_drop(uint16_t n)
{
  s_tail = (uint16_t)((s_tail + n) % ZDT_RX_RING_SIZE);
}

static void ring_push(uint8_t b)
{
  uint16_t next = (uint16_t)((s_head + 1U) % ZDT_RX_RING_SIZE);
  if (next == s_tail)
  {
    s_tail = (uint16_t)((s_tail + 1U) % ZDT_RX_RING_SIZE); /* 满丢最旧 */
  }
  s_ring[s_head] = b;
  s_head = next;
}

void zdt_uart_on_bytes(const uint8_t *data, uint16_t len)
{
  if (data == NULL)
  {
    return;
  }
  for (uint16_t i = 0U; i < len; i++)
  {
    ring_push(data[i]);
  }
}

/* 回包固定长度（手册）；未知按 4 字节状态应答处理 */
static uint8_t reply_len(uint8_t func)
{
  switch (func)
  {
    case 0x1F: return 7;                 /* 版本 */
    case 0x20: return 7;                 /* 相电阻/电感 */
    case 0x24: case 0x26: case 0x27:
    case 0x31: case 0x38: return 5;      /* u16 读 */
    case 0x32: case 0x33: case 0x34:
    case 0x36: case 0x37: return 8;      /* s32 读 */
    case 0x35: return 6;                 /* 转速 */
    case 0x39: return 5;                 /* 温度 */
    case 0x3C: return 5;                 /* 回零+状态 */
    default:   return 4;                 /* 02/E2/EE/9F 状态应答 */
  }
}

/* ===================== 事件 ===================== */

static void evt_push(zdt_async_evt_t evt, uint8_t addr, uint8_t func)
{
  uint8_t next = (uint8_t)((s_evt_w + 1U) % ZDT_EVT_Q_SIZE);
  if (next == s_evt_r)
  {
    s_evt_r = (uint8_t)((s_evt_r + 1U) % ZDT_EVT_Q_SIZE); /* 满丢最旧 */
  }
  s_evt_q[s_evt_w].evt = evt;
  s_evt_q[s_evt_w].addr = addr;
  s_evt_q[s_evt_w].func = func;
  s_evt_w = next;
  if (s_evt_cb != NULL)
  {
    s_evt_cb(evt, addr, func);
  }
}

void zdt_set_event_callback(zdt_event_cb_t cb) { s_evt_cb = cb; }

int zdt_pop_event(zdt_async_evt_t *evt, uint8_t *addr, uint8_t *func)
{
  if (s_evt_r == s_evt_w)
  {
    return 0;
  }
  if (evt != NULL) { *evt = s_evt_q[s_evt_r].evt; }
  if (addr != NULL) { *addr = s_evt_q[s_evt_r].addr; }
  if (func != NULL) { *func = s_evt_q[s_evt_r].func; }
  s_evt_r = (uint8_t)((s_evt_r + 1U) % ZDT_EVT_Q_SIZE);
  return 1;
}

/* ===================== 帧处理 ===================== */

static int is_async_done_frame(const uint8_t *f, uint16_t len)
{
  if (len != 4U || f[2] != ZDT_ACK_DONE || f[3] != s_cs)
  {
    return 0;
  }
  return (f[1] == 0xF5U || f[1] == 0xFBU || f[1] == 0xFDU || f[1] == 0x9AU);
}

static void dispatch_async_done(const uint8_t *f)
{
  if (f[1] == 0xF5U)
  {
    evt_push(ZDT_EVT_TORQUE_DONE, f[0], f[1]);
  }
  else if (f[1] == 0x9AU)
  {
    evt_push(ZDT_EVT_HOME_DONE, f[0], f[1]);
  }
  else
  {
    evt_push(ZDT_EVT_POS_DONE, f[0], f[1]); /* FB / FD */
  }
}

static int frame_addr_ok(uint8_t addr)
{
  if (s_wait_active)
  {
    if (s_expect_addr == 0x00U) { return 1; }
    return (addr == s_expect_addr) || (addr == s_addr);
  }
  return (addr == s_addr) || (addr == 0x00U) || (addr == 1U);
}

static void note_ctrl_ack_stats(const uint8_t *f, uint16_t len)
{
  if (f == NULL || len < 3U)
  {
    return;
  }
  if (f[1] != 0xF6U && f[1] != 0xF3U)
  {
    return;
  }
  s_last_ack = f[2];
  if (f[2] == ZDT_ACK_OK || f[2] == ZDT_ACK_HOME_LIM ||
      f[2] == ZDT_ACK_LIM || f[2] == ZDT_ACK_DONE)
  {
    s_ok_cnt++;
  }
  else
  {
    s_nack_cnt++;
  }
}

static void handle_frame(const uint8_t *f, uint16_t len)
{
  if (len < 4U || f[len - 1U] != s_cs)
  {
    return;
  }
  if (!frame_addr_ok(f[0]))
  {
    return;
  }

  note_ctrl_ack_stats(f, len);

  /* 异步完成先处理，不抢占同功能码的 02 应答 */
  if (is_async_done_frame(f, len))
  {
    dispatch_async_done(f);
    return;
  }

  if (s_wait_active && !s_wait_done && f[1] == s_expect_func)
  {
    if (s_expect_addr != 0x00U && f[0] != s_expect_addr && f[0] != s_addr)
    {
      return;
    }
    if (len > ZDT_RX_BUF_SIZE)
    {
      len = ZDT_RX_BUF_SIZE;
    }
    memcpy(s_wait_resp, f, len);
    s_wait_len = len;
    s_wait_done = 1U;
    if (len >= 3U)
    {
      s_last_ack = f[2];
    }
  }
}

void zdt_poll_rx(void)
{
  while (ring_count() >= 2U)
  {
    uint8_t func = ring_peek(1U);
    uint8_t len;

    /* 0x1F 版本应答：V1.03 为 7 字节，V2.0.x 为 8 字节，按 0x6B 切帧兼容 */
    if (func == 0x1FU)
    {
      uint16_t avail = ring_count();
      uint16_t max = (avail > ZDT_RX_BUF_SIZE) ? ZDT_RX_BUF_SIZE : avail;
      len = 0U;
      for (uint16_t n = 4U; n <= max; n++)
      {
        if (ring_peek((uint16_t)(n - 1U)) == s_cs)
        {
          len = (uint8_t)n;
          break;
        }
      }
      if (len == 0U)
      {
        return;
      }
    }
    else
    {
      len = reply_len(func);
      if (ring_count() < len)
      {
        return;
      }
      if (ring_peek((uint16_t)(len - 1U)) != s_cs)
      {
        ring_drop(1U);
        continue;
      }
    }

    uint8_t f[ZDT_RX_BUF_SIZE];
    for (uint8_t i = 0U; i < len; i++)
    {
      f[i] = ring_peek(i);
    }
    ring_drop(len);
    handle_frame(f, len);
  }
}

/* ===================== 应答校验 ===================== */

zdt_status_t zdt_validate_reply(const uint8_t *resp, uint16_t rlen,
                                uint8_t expect_addr, uint8_t expect_func)
{
  if (resp == NULL || rlen < 4U)
  {
    return ZDT_ERR_FORMAT;
  }
  if (resp[rlen - 1U] != s_cs)
  {
    return ZDT_ERR_CHECKSUM;
  }
  if (expect_addr != 0U && resp[0] != expect_addr)
  {
    return ZDT_ERR_ADDR;
  }
  if (resp[1] != expect_func)
  {
    return ZDT_ERR_FUNC;
  }
  return ZDT_OK;
}

/* ===================== 发送 ===================== */

zdt_status_t zdt_tx_only(const uint8_t *req, uint16_t req_len)
{
  if (req == NULL || req_len == 0U)
  {
    return ZDT_ERR_PARAM;
  }
  if (UART1_TxReady() == 0U)
  {
    return ZDT_ERR_BUSY;
  }
  return (UART1_DMA_Send(req, req_len) == HAL_OK) ? ZDT_OK : ZDT_ERR_HAL;
}

zdt_status_t zdt_req_begin(const uint8_t *req, uint16_t req_len,
                           uint8_t expect_addr, uint8_t expect_func)
{
  if (req == NULL || req_len < 2U)
  {
    return ZDT_ERR_PARAM;
  }
  if (s_wait_active)
  {
    return ZDT_ERR_BUSY;
  }
  if (UART1_TxReady() == 0U)
  {
    return ZDT_ERR_BUSY;
  }

  s_expect_addr = expect_addr;
  s_expect_func = expect_func;
  s_wait_done = 0U;
  s_wait_len = 0U;
  s_last_ack = 0U;
  s_wait_active = 1U;
  s_t0 = HAL_GetTick();

  if (UART1_DMA_Send(req, req_len) != HAL_OK)
  {
    s_wait_active = 0U;
    return ZDT_ERR_HAL;
  }
  return ZDT_OK;
}

uint8_t zdt_req_is_pending(void)
{
  return (s_wait_active != 0U) ? 1U : 0U;
}

int zdt_req_poll(uint8_t *resp, uint16_t *resp_len, uint32_t timeout_ms)
{
  if (s_wait_active == 0U)
  {
    return -1;
  }

  zdt_poll_rx();

  if (s_wait_done)
  {
    uint16_t n = s_wait_len;
    if (resp != NULL && resp_len != NULL)
    {
      if (n > ZDT_RX_BUF_SIZE)
      {
        n = ZDT_RX_BUF_SIZE;
      }
      memcpy(resp, s_wait_resp, n);
      *resp_len = n;
      if (n >= 3U)
      {
        s_last_ack = resp[2];
      }
    }
    s_wait_active = 0U;
    return 1;
  }

  if ((HAL_GetTick() - s_t0) > timeout_ms)
  {
    s_wait_active = 0U;
    return -1;
  }
  return 0;
}

zdt_status_t zdt_tx_rx_expect(const uint8_t *req, uint16_t req_len,
                              uint8_t expect_addr, uint8_t expect_func,
                              uint8_t *resp, uint16_t *resp_len,
                              uint32_t timeout_ms)
{
  zdt_status_t st = zdt_req_begin(req, req_len, expect_addr, expect_func);
  if (st != ZDT_OK)
  {
    return st;
  }

  for (;;)
  {
    int pr = zdt_req_poll(resp, resp_len, timeout_ms);
    if (pr == 1)
    {
      return ZDT_OK;
    }
    if (pr < 0)
    {
      return ZDT_ERR_TIMEOUT;
    }
  }
}

zdt_status_t zdt_tx_rx(const uint8_t *req, uint16_t req_len,
                       uint8_t *resp, uint16_t *resp_len,
                       uint32_t timeout_ms)
{
  if (req == NULL || req_len < 2U)
  {
    return ZDT_ERR_PARAM;
  }
  return zdt_tx_rx_expect(req, req_len, req[0], req[1], resp, resp_len, timeout_ms);
}

zdt_status_t zdt_cmd_raw(const uint8_t *payload, uint16_t payload_len,
                         uint8_t *resp, uint16_t *resp_len,
                         uint32_t timeout_ms)
{
  uint8_t frame[ZDT_TX_BUF_SIZE];
  if (payload == NULL || payload_len == 0U ||
      (payload_len + 1U) > ZDT_TX_BUF_SIZE)
  {
    return ZDT_ERR_PARAM;
  }
  memcpy(frame, payload, payload_len);
  uint16_t flen = zdt_frame_append_checksum(frame, payload_len);
  zdt_status_t st = zdt_tx_rx(frame, flen, resp, resp_len, timeout_ms);
  if (st != ZDT_OK)
  {
    return st;
  }
  return zdt_validate_reply(resp, *resp_len, payload[0], payload[1]);
}

static int zdt_status_byte_ok(uint8_t st)
{
  return (st == ZDT_ACK_OK || st == ZDT_ACK_HOME_LIM ||
          st == ZDT_ACK_LIM || st == ZDT_ACK_DONE);
}

zdt_status_t zdt_cmd_simple(const uint8_t *payload, uint16_t payload_len,
                            uint8_t expect_func, uint32_t timeout_ms)
{
  uint8_t resp[ZDT_RX_BUF_SIZE];
  uint16_t rlen = 0U;
  zdt_status_t st = zdt_cmd_raw(payload, payload_len, resp, &rlen, timeout_ms);
  if (st != ZDT_OK)
  {
    return st;
  }
  (void)expect_func;
  if (rlen < 4U)
  {
    return ZDT_ERR_FORMAT;
  }
  s_last_ack = resp[2];
  if (resp[2] == ZDT_ACK_PARAM || resp[2] == ZDT_ACK_FORMAT)
  {
    return ZDT_ERR_NACK;
  }
  if (!zdt_status_byte_ok(resp[2]))
  {
    return ZDT_ERR_NACK;
  }
  return ZDT_OK;
}

/* ===================== 统计 ===================== */

void ZDT_CommStats_Get(uint32_t *ok, uint32_t *nack)
{
  if (ok != NULL) { *ok = s_ok_cnt; }
  if (nack != NULL) { *nack = s_nack_cnt; }
}

void ZDT_CommStats_Reset(void)
{
  s_ok_cnt = 0U;
  s_nack_cnt = 0U;
}
