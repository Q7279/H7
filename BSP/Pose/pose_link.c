/**
 * @file pose_link.c
 * @brief F3-Pose 位姿帧解析：AA55 + LEN + CRC8 + DATA + CRC16
 *
 * 状态机按字节推进，不阻塞、不分配内存；缓冲区最大 240 B DATA。
 * 校验与字段布局对照 F3-Pose 的 Algo/pose_protocol.c：
 *   - CRC8/SMBUS（poly 0x07，init 0）覆盖 SOF+LEN 共 4 字节；
 *   - CRC16/CCITT-FALSE（poly 0x1021，init 0xFFFF）覆盖整段 DATA；
 *   - DATA 首字节为 0x01（位姿类型），X/Y 为 int32、Yaw 为 u16，全部小端。
 */
#include "pose_link.h"

#include "main.h"

#include <math.h>
#include <string.h>

#define POSE_DATA_TYPE 0x01U
#define POSE_PI 3.14159265f

typedef enum {
  POSE_ST_SOF0 = 0,
  POSE_ST_SOF1,
  POSE_ST_LEN0,
  POSE_ST_LEN1,
  POSE_ST_CRC8,
  POSE_ST_DATA,
  POSE_ST_CRC16L,
  POSE_ST_CRC16H
} pose_rx_state_t;

static uint8_t s_hdr[4];                    /* AA 55 LEN_lo LEN_hi */
static uint8_t s_data[POSELINK_MAX_DATA_LEN];
static uint16_t s_len;                      /* 本帧 DATA 长度 */
static uint16_t s_idx;                      /* 已收 DATA 字节数 */
static uint8_t s_state;                     /* pose_rx_state_t */
static uint8_t s_crc16_lo;
static uint32_t s_ok;                       /* CRC 通过的帧数 */
static uint32_t s_bad;                      /* CRC/长度/类型错误 */
static pose_link_t s_latest;                /* 最近一帧（原始局部系） */
static volatile uint32_t s_seq;             /* 帧写入序号：奇数=正在写，供读者重试 */
static uint8_t s_fresh;                     /* 1=有新帧未被 PoseLink_Get 取走 */
static float s_ox;                          /* 原点平移 (m) */
static float s_oy;
static float s_oyaw;                        /* 原点航向 (rad) */

static uint8_t crc8_smbus(const uint8_t *data, uint16_t len)
{
  uint8_t crc = 0U;
  uint16_t i;
  uint8_t bit;

  for (i = 0U; i < len; i++)
  {
    crc ^= data[i];
    for (bit = 0U; bit < 8U; bit++)
    {
      if ((crc & 0x80U) != 0U)
      {
        crc = (uint8_t)((crc << 1U) ^ 0x07U);
      }
      else
      {
        crc = (uint8_t)(crc << 1U);
      }
    }
  }
  return crc;
}

static uint16_t crc16_ccitt(const uint8_t *data, uint16_t len)
{
  uint16_t crc = 0xFFFFU;
  uint16_t i;
  uint8_t bit;

  for (i = 0U; i < len; i++)
  {
    crc ^= (uint16_t)((uint16_t)data[i] << 8U);
    for (bit = 0U; bit < 8U; bit++)
    {
      if ((crc & 0x8000U) != 0U)
      {
        crc = (uint16_t)((crc << 1U) ^ 0x1021U);
      }
      else
      {
        crc = (uint16_t)(crc << 1U);
      }
    }
  }
  return crc;
}

static uint16_t rd_u16_le(const uint8_t *p)
{
  return (uint16_t)((uint16_t)p[0] | ((uint16_t)p[1] << 8U));
}

static uint32_t rd_u32_le(const uint8_t *p)
{
  return (uint32_t)p[0] | ((uint32_t)p[1] << 8U) | ((uint32_t)p[2] << 16U) |
         ((uint32_t)p[3] << 24U);
}

/** 一帧 CRC 通过后解析 DATA；失败计入 bad */
static void pose_parse_data(void)
{
  uint16_t flags;
  uint16_t yaw;
  int32_t x;
  int32_t y;

  if (s_data[0] != POSE_DATA_TYPE)
  {
    s_bad++;
    return;
  }

  flags = rd_u16_le(&s_data[5]);
  x = (int32_t)rd_u32_le(&s_data[7]);
  y = (int32_t)rd_u32_le(&s_data[11]);
  yaw = rd_u16_le(&s_data[15]);

  s_seq++; /* 奇数：正在覆盖 s_latest，读者见奇数会重试 */
  s_latest.sample_time_ms = rd_u32_le(&s_data[1]);
  s_latest.flags = flags;
  s_latest.x_milli_mm = x;
  s_latest.y_milli_mm = y;
  s_latest.yaw_centi_deg = (yaw < 36000U) ? yaw : 0U;
  s_latest.valid = ((flags & POSELINK_FLAG_VALID) != 0U) ? 1U : 0U;
  s_latest.rx_time_ms = HAL_GetTick();
  s_seq++; /* 偶数：写入完成 */
  s_fresh = 1U;
  s_ok++;
}

/** 无锁快照：ISR 写 s_latest 时，读者遇奇数序号/序号变化就重试 */
static void pose_snapshot(pose_link_t *out)
{
  uint32_t seq;

  do
  {
    seq = s_seq;
    *out = s_latest;
  } while (((seq & 1U) != 0U) || (seq != s_seq));
}

void PoseLink_Init(void)
{
  memset(s_hdr, 0, sizeof(s_hdr));
  memset(s_data, 0, sizeof(s_data));
  memset(&s_latest, 0, sizeof(s_latest));
  s_len = 0U;
  s_idx = 0U;
  s_state = (uint8_t)POSE_ST_SOF0;
  s_crc16_lo = 0U;
  s_ok = 0U;
  s_bad = 0U;
  s_seq = 0U;
  s_fresh = 0U;
  s_ox = 0.0f;
  s_oy = 0.0f;
  s_oyaw = 0.0f;
}

void PoseLink_OnByte(uint8_t byte)
{
  switch (s_state)
  {
  case POSE_ST_SOF0:
    if (byte == POSELINK_SOF0)
    {
      s_hdr[0] = byte;
      s_state = (uint8_t)POSE_ST_SOF1;
    }
    break;

  case POSE_ST_SOF1:
    if (byte == POSELINK_SOF1)
    {
      s_hdr[1] = byte;
      s_state = (uint8_t)POSE_ST_LEN0;
    }
    else if (byte != POSELINK_SOF0)
    {
      s_state = (uint8_t)POSE_ST_SOF0; /* 连续 AA 时继续等 55 */
    }
    break;

  case POSE_ST_LEN0:
    s_hdr[2] = byte;
    s_state = (uint8_t)POSE_ST_LEN1;
    break;

  case POSE_ST_LEN1:
    s_hdr[3] = byte;
    s_len = rd_u16_le(&s_hdr[2]);
    if (s_len < POSELINK_BASE_DATA_LEN || s_len > POSELINK_MAX_DATA_LEN)
    {
      s_bad++;
      s_state = (uint8_t)POSE_ST_SOF0;
      break;
    }
    s_state = (uint8_t)POSE_ST_CRC8;
    break;

  case POSE_ST_CRC8:
    if (crc8_smbus(s_hdr, 4U) != byte)
    {
      s_bad++;
      s_state = (uint8_t)POSE_ST_SOF0;
      break;
    }
    s_idx = 0U;
    s_state = (uint8_t)POSE_ST_DATA;
    break;

  case POSE_ST_DATA:
    s_data[s_idx] = byte;
    s_idx++;
    if (s_idx >= s_len)
    {
      s_state = (uint8_t)POSE_ST_CRC16L;
    }
    break;

  case POSE_ST_CRC16L:
    s_crc16_lo = byte;
    s_state = (uint8_t)POSE_ST_CRC16H;
    break;

  case POSE_ST_CRC16H:
  {
    uint16_t want = (uint16_t)((uint16_t)s_crc16_lo | ((uint16_t)byte << 8U));

    if (crc16_ccitt(s_data, s_len) != want)
    {
      s_bad++;
    }
    else
    {
      pose_parse_data();
    }
    s_state = (uint8_t)POSE_ST_SOF0;
    break;
  }

  default:
    s_state = (uint8_t)POSE_ST_SOF0;
    break;
  }
}

uint8_t PoseLink_Get(pose_link_t *out)
{
  if (out == 0)
  {
    return 0U;
  }
  pose_snapshot(out);
  if (s_fresh == 0U)
  {
    return 0U;
  }
  s_fresh = 0U;
  return 1U;
}

uint8_t PoseLink_GetLocal(float *x_m, float *y_m, float *yaw_rad)
{
  pose_link_t snap;

  pose_snapshot(&snap);
  if (snap.valid == 0U)
  {
    return 0U;
  }
  if (x_m != 0)
  {
    *x_m = (float)snap.x_milli_mm * 1.0e-6f;
  }
  if (y_m != 0)
  {
    *y_m = (float)snap.y_milli_mm * 1.0e-6f;
  }
  if (yaw_rad != 0)
  {
    *yaw_rad = (float)snap.yaw_centi_deg * 0.01f * 0.01745329252f;
  }
  return 1U;
}

void PoseLink_SetOrigin(float x_m, float y_m, float yaw_rad)
{
  s_ox = x_m;
  s_oy = y_m;
  s_oyaw = yaw_rad;
}

uint8_t PoseLink_GetWorld(float *x_m, float *y_m, float *yaw_rad)
{
  pose_link_t snap;
  float lx, ly, lr, c, s, w;

  pose_snapshot(&snap);
  if (snap.valid == 0U)
  {
    return 0U;
  }

  lx = (float)snap.x_milli_mm * 1.0e-6f; /* 0.001 mm → m */
  ly = (float)snap.y_milli_mm * 1.0e-6f;
  lr = (float)snap.yaw_centi_deg * 0.01f * 0.01745329252f; /* 0.01° → rad */

  c = cosf(s_oyaw);
  s = sinf(s_oyaw);
  if (x_m != 0)
  {
    *x_m = s_ox + c * lx - s * ly;
  }
  if (y_m != 0)
  {
    *y_m = s_oy + s * lx + c * ly;
  }
  if (yaw_rad != 0)
  {
    w = s_oyaw + lr;
    while (w > POSE_PI)
    {
      w -= 2.0f * POSE_PI;
    }
    while (w <= -POSE_PI)
    {
      w += 2.0f * POSE_PI;
    }
    *yaw_rad = w;
  }
  return 1U;
}

uint8_t PoseLink_IsFresh(uint32_t now_ms, uint32_t max_age_ms)
{
  pose_link_t snap;

  pose_snapshot(&snap);
  if (snap.valid == 0U)
  {
    return 0U;
  }
  return ((now_ms - snap.rx_time_ms) <= max_age_ms) ? 1U : 0U;
}

void PoseLink_GetStats(uint32_t *ok, uint32_t *bad)
{
  if (ok != 0)
  {
    *ok = s_ok;
  }
  if (bad != 0)
  {
    *bad = s_bad;
  }
}
