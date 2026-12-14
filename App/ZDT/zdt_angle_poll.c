/**
 * @file zdt_angle_poll.c
 * @brief 四轮实时位置（0x36）非阻塞轮询：4 地址表 + 一个等待状态
 */
#include "zdt_angle_poll.h"
#include "zdt_protocol.h"

#define ZDT_ANGLE_TIMEOUT_MS 30U

static uint8_t s_addr[4] = { 1U, 2U, 3U, 4U };
static uint8_t s_idx;
static uint8_t s_waiting;
static int32_t s_counts[4];
static uint8_t s_valid[4];

void ZDT_AnglePoll_Init(const uint8_t addr[4])
{
  if (addr != NULL)
  {
    for (uint8_t i = 0U; i < 4U; i++)
    {
      s_addr[i] = addr[i];
    }
  }
  s_idx = 0U;
  s_waiting = 0U;
  for (uint8_t i = 0U; i < 4U; i++)
  {
    s_counts[i] = 0;
    s_valid[i] = 0U;
  }
}

void ZDT_AnglePoll_Step(void)
{
  uint8_t resp[ZDT_RX_BUF_SIZE];
  uint16_t rlen = 0U;

  if (s_waiting != 0U)
  {
    int pr = zdt_req_poll(resp, &rlen, ZDT_ANGLE_TIMEOUT_MS);
    if (pr == 0)
    {
      return;
    }
    s_waiting = 0U;
    if (pr == 1 && rlen >= 8U && resp[1] == 0x36U)
    {
      s_counts[s_idx] = zdt_parse_signed_u32(resp[2], zdt_get_u32_be(&resp[3]));
      s_valid[s_idx] = 1U;
    }
    s_idx = (uint8_t)((s_idx + 1U) & 3U);
    return;
  }

  if (zdt_req_is_pending() != 0U)
  {
    return;
  }

  uint8_t frame[4] = { s_addr[s_idx], 0x36U, 0U, 0U };
  uint16_t flen = zdt_frame_append_checksum(frame, 2U);
  if (zdt_req_begin(frame, flen, s_addr[s_idx], 0x36U) == ZDT_OK)
  {
    s_waiting = 1U;
  }
  else
  {
    s_idx = (uint8_t)((s_idx + 1U) & 3U);
  }
}

uint8_t ZDT_AnglePoll_Get(uint8_t idx, int32_t *counts, float *deg_out)
{
  if (idx >= 4U || s_valid[idx] == 0U)
  {
    return 0U;
  }
  if (counts != NULL)
  {
    *counts = s_counts[idx];
  }
  if (deg_out != NULL)
  {
    *deg_out = ((float)s_counts[idx] * 360.0f) / 65536.0f;
  }
  return 1U;
}
