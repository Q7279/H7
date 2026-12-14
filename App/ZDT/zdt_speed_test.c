/**
 * @file zdt_speed_test.c
 * @brief 十组速度用例：多机速度帧 + A4 调速时间/稳态误差
 *
 * 校验：
 *   1) 串口信息：37 字节速度帧 A1..A4 子包（addr/F6/dir/rpm/accel/sync/6B）与
 *      独立期望表一致；首例还校验 29 字节使能帧（A1..A4）。
 *   2) 调速时间：帧发完 20 ms 后开始，每 5 ms 读 A4 的 0x35，按“方向正确”统计
 *      起步（≥5 rpm）/90%/95%/±5% 到达时刻，以及最终稳态误差。
 * 结果存 g_zdt_speed_case[10]，串口/ SWD 均可看。
 */
#include "zdt_speed_test.h"

#include "actuator.h"
#include "dbg.h"
#include "main.h"
#include "mecanum.h"
#include "mission_cfg.h"
#include "nav_cfg.h"
#include "usart.h"
#include "zdt_cmd.h"
#include "zdt_protocol.h"

#include <string.h>

#if ZDT_SPEED_TEST

#define SPD_CASE_N 10U
#define SPD_MEASURE_MS 6000U /* 单例最多测 6 s */
#define SPD_POLL_MS 5U       /* 读速间隔 */

typedef struct {
  float vx, vy, w;
} spd_in_t;

typedef struct {
  uint32_t pass;
  uint32_t frame_ok;
  uint32_t speed_ok;
  int32_t final_rpm;
  uint32_t cmd_dir;
  uint32_t cmd_rpm;
  uint32_t t_first_ms; /* 方向正确且 |v|≥5 rpm */
  uint32_t t90_ms;     /* 方向正确且 |v|≥90% */
  uint32_t t95_ms;     /* 方向正确且 |v|≥95% */
  uint32_t t_in5_ms;   /* 方向正确且 |误差|≤5% 连续 3 次 */
  int32_t max_abs_rpm;
  int32_t err_permille; /* (final-want)/target*1000 */
  uint32_t frame_len;
  uint8_t frame[40];
} spd_case_t;

spd_case_t g_zdt_speed_case[SPD_CASE_N];
volatile uint32_t g_zdt_speed_done;

static const spd_in_t k_in[SPD_CASE_N] = {
    {0.5f, 0.0f, 0.0f},  {-0.5f, 0.0f, 0.0f}, {0.0f, 0.3f, 0.0f},
    {0.0f, -0.3f, 0.0f}, {0.0f, 0.0f, 0.5f},  {0.0f, 0.0f, -0.5f},
    {0.3f, 0.3f, 0.0f},  {0.8f, 0.0f, 0.0f},  {1.2f, 0.0f, 0.0f},
    {0.0f, 0.0f, 0.0f},
};

static const uint8_t k_dir[SPD_CASE_N][4] = {
    {0, 0, 0, 0}, {1, 1, 1, 1}, {1, 0, 0, 1}, {0, 1, 1, 0}, {1, 0, 1, 0},
    {0, 1, 0, 1}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0}, {0, 0, 0, 0},
};

static const uint16_t k_rpm[SPD_CASE_N][4] = {
    {95, 95, 95, 95},      {95, 95, 95, 95},      {57, 57, 57, 57},
    {57, 57, 57, 57},      {29, 29, 29, 29},      {29, 29, 29, 29},
    {0, 115, 115, 0},      {153, 153, 153, 153},  {191, 191, 191, 191},
    {0, 0, 0, 0},
};

static volatile uint8_t s_cap[64];
static volatile uint16_t s_cap_len;
static volatile uint32_t s_cap_seq;

void ZDT_SpeedTest_OnFrame(const uint8_t *frame, uint16_t len)
{
  uint16_t i;

  if (frame == 0 || len == 0U || len > 64U)
  {
    return;
  }
  for (i = 0U; i < len; i++)
  {
    s_cap[i] = frame[i];
  }
  s_cap_len = len;
  s_cap_seq++;
}

static uint8_t frame_is_enable(const uint8_t *f, uint16_t len)
{
  uint8_t i;

  if (len != 29U || f[0] != 0x00U || f[1] != 0xAAU || f[2] != 0x00U ||
      f[3] != 29U || f[28] != 0x6BU)
  {
    return 0U;
  }
  for (i = 0U; i < 4U; i++)
  {
    const uint8_t *p = &f[4U + 6U * i];

    if (p[0] != (uint8_t)(i + 1U) || p[1] != 0xF3U || p[2] != 0xABU ||
        p[3] != 0x01U || p[4] != 0x00U || p[5] != 0x6BU)
    {
      return 0U;
    }
  }
  return 1U;
}

static uint8_t frame_is_speed(const uint8_t *f, uint16_t len, uint8_t ci)
{
  uint8_t i;

  if (len != 37U || f[0] != 0x00U || f[1] != 0xAAU || f[2] != 0x00U ||
      f[3] != 37U || f[36] != 0x6BU)
  {
    return 0U;
  }
  for (i = 0U; i < 4U; i++)
  {
    const uint8_t *p = &f[4U + 8U * i];

    if (p[0] != (uint8_t)(i + 1U) || p[1] != 0xF6U)
    {
      return 0U;
    }
    if (p[2] != k_dir[ci][i] || zdt_get_u16_be(&p[3]) != k_rpm[ci][i])
    {
      return 0U;
    }
    if (p[5] != (uint8_t)NAV_VEL_ACCEL_EMM || p[6] != 0x00U || p[7] != 0x6BU)
    {
      return 0U;
    }
  }
  return 1U;
}

/**
 * @brief 帧发完后测 A4 调速：方向感知，间隔 5 ms
 * @param rpm 目标幅值；dir 1=负方向
 */
static void measure_speed(uint16_t rpm, uint8_t dir, spd_case_t *out)
{
  uint32_t t0 = HAL_GetTick();
  int32_t want = (dir != 0U) ? -(int32_t)rpm : (int32_t)rpm;
  int32_t sgn = (want >= 0) ? 1 : -1;
  int32_t av;
  int16_t v = 0;
  uint32_t t;
  uint8_t in5_cnt = 0U;
  uint8_t stop_cnt = 0U;

  out->t_first_ms = 0U;
  out->t90_ms = 0U;
  out->t95_ms = 0U;
  out->t_in5_ms = 0U;
  out->max_abs_rpm = 0;
  out->final_rpm = 0;
  out->err_permille = 0;

  zdt_set_addr(4U);
  HAL_Delay(20U); /* 先让电机解析速度帧，避免立刻读速冲突 */

  for (;;)
  {
    if (ZDT_ReadSpeed(&v) == ZDT_OK)
    {
      t = HAL_GetTick() - t0;
      av = (v < 0) ? -(int32_t)v : (int32_t)v;
      if (av > out->max_abs_rpm)
      {
        out->max_abs_rpm = av;
      }
      out->final_rpm = (int32_t)v;

      if (rpm == 0U)
      {
        if (av <= 5)
        {
          stop_cnt++;
          if (stop_cnt >= 3U && out->t_in5_ms == 0U)
          {
            out->t_in5_ms = t;
          }
        }
        else
        {
          stop_cnt = 0U;
        }
      }
      else if ((v * sgn) > 0) /* 方向正确才统计 */
      {
        if (out->t_first_ms == 0U && av >= 5)
        {
          out->t_first_ms = t;
        }
        if (out->t90_ms == 0U && av * 10 >= (int32_t)rpm * 9)
        {
          out->t90_ms = t;
        }
        if (out->t95_ms == 0U && av * 20 >= (int32_t)rpm * 19)
        {
          out->t95_ms = t;
        }
        if (out->t_in5_ms == 0U)
        {
          int32_t tol = (int32_t)rpm / 20; /* ±5% */
          if (tol < 2)
          {
            tol = 2;
          }
          if (v >= want - tol && v <= want + tol)
          {
            in5_cnt++;
            if (in5_cnt >= 3U)
            {
              out->t_in5_ms = t;
            }
          }
          else
          {
            in5_cnt = 0U;
          }
        }
      }
    }

    if (out->t_in5_ms != 0U)
    {
      break;
    }
    if ((HAL_GetTick() - t0) >= SPD_MEASURE_MS)
    {
      break;
    }
    HAL_Delay(SPD_POLL_MS);
  }

  if (rpm == 0U)
  {
    out->speed_ok = (out->t_in5_ms != 0U) ? 1U : 0U;
    out->err_permille = (int32_t)out->final_rpm * 1000;
  }
  else
  {
    out->speed_ok = (out->t90_ms != 0U) ? 1U : 0U;
    out->err_permille =
        (int32_t)(((int64_t)(out->final_rpm - want) * 1000) / (int64_t)rpm);
  }
}

void ZDT_SpeedTest_Run(void)
{
  mec_t geom;
  uint8_t ci;

  geom.R = MISSION_WHEEL_R_M;
  geom.lx = MISSION_LX_M;
  geom.ly = MISSION_LY_M;

  zdt_set_checksum_fixed(0x6BU);
  g_zdt_speed_done = 0U;
  DBG_Print("\r\n[spd] multi-frame + ramp timing\r\n");

  for (ci = 0U; ci < (uint8_t)SPD_CASE_N; ci++)
  {
    uint16_t need = (ci == 0U) ? 2U : 1U;
    uint16_t got = 0U;
    uint32_t seq = s_cap_seq;
    uint32_t i;
    uint8_t f_en[64];
    uint8_t f_sp[64];
    uint16_t len_en = 0U;
    uint16_t len_sp = 0U;
    uint8_t frame_ok;

    Actuator_WheelVel(&geom, k_in[ci].vx, k_in[ci].vy, k_in[ci].w);

    for (i = 0U; i < 3000U && got < need; i++)
    {
      Actuator_Poll();
      if (s_cap_seq != seq)
      {
        uint16_t l = s_cap_len;

        if (l == 29U)
        {
          memcpy(f_en, (const void *)s_cap, l);
          len_en = l;
          got++;
        }
        else if (l == 37U)
        {
          memcpy(f_sp, (const void *)s_cap, l);
          len_sp = l;
          got++;
        }
        seq = s_cap_seq;
      }
      HAL_Delay(1U);
    }

    /* 等这一帧从 DMA 发完，作为 0 时刻 */
    for (i = 0U; i < 20U && UART1_TxReady() == 0U; i++)
    {
      HAL_Delay(1U);
    }

    frame_ok = (len_sp == 37U) ? frame_is_speed(f_sp, len_sp, ci) : 0U;
    if (ci == 0U && len_en == 29U)
    {
      frame_ok = (uint8_t)(frame_ok & frame_is_enable(f_en, len_en));
    }

    measure_speed(k_rpm[ci][3], k_dir[ci][3], &g_zdt_speed_case[ci]);

    g_zdt_speed_case[ci].frame_ok = (uint32_t)frame_ok;
    g_zdt_speed_case[ci].cmd_dir = (uint32_t)k_dir[ci][3];
    g_zdt_speed_case[ci].cmd_rpm = (uint32_t)k_rpm[ci][3];
    g_zdt_speed_case[ci].frame_len = (uint32_t)len_sp;
    memset(g_zdt_speed_case[ci].frame, 0, sizeof(g_zdt_speed_case[ci].frame));
    if (len_sp <= (uint16_t)sizeof(g_zdt_speed_case[ci].frame))
    {
      memcpy(g_zdt_speed_case[ci].frame, f_sp, len_sp);
    }
    g_zdt_speed_case[ci].pass =
        (uint32_t)((frame_ok != 0U && g_zdt_speed_case[ci].speed_ok != 0U) ? 1U : 0U);

    DBG_Printf("[spd] c%u fr=%u ok=%u first=%lu t90=%lu t95=%lu in5=%lu ms "
               "final=%ld err=%ldpermil max=%ld len=%u\r\n",
               (unsigned)ci, (unsigned)frame_ok,
               (unsigned)g_zdt_speed_case[ci].speed_ok,
               (unsigned long)g_zdt_speed_case[ci].t_first_ms,
               (unsigned long)g_zdt_speed_case[ci].t90_ms,
               (unsigned long)g_zdt_speed_case[ci].t95_ms,
               (unsigned long)g_zdt_speed_case[ci].t_in5_ms,
               (long)g_zdt_speed_case[ci].final_rpm,
               (long)g_zdt_speed_case[ci].err_permille,
               (long)g_zdt_speed_case[ci].max_abs_rpm, (unsigned)len_sp);
  }

  zdt_set_addr(4U);
  (void)ZDT_Stop(0U);
  g_zdt_speed_done = 1U;
  DBG_Print("[spd] done\r\n");
}

/* ---------------- 从静止起步的关键档位测量 ---------------- */

#define REST_N 5U

static const uint8_t k_rest_idx[REST_N] = {0U, 4U, 2U, 8U, 1U}; /* +95,+29,-57,+191,-95 */

spd_case_t g_zdt_rest_case[REST_N];
volatile uint32_t g_zdt_rest_done;

static void send_zero(const mec_t *g, uint8_t need)
{
  uint32_t seq = s_cap_seq;
  uint32_t i;
  uint8_t got = 0U;

  Actuator_WheelVel(g, 0.0f, 0.0f, 0.0f);
  for (i = 0U; i < 800U && got < need; i++)
  {
    Actuator_Poll();
    if (s_cap_seq != seq)
    {
      got++;
      seq = s_cap_seq;
    }
    HAL_Delay(1U);
  }
  for (i = 0U; i < 20U && UART1_TxReady() == 0U; i++)
  {
    HAL_Delay(1U);
  }
}

static void wait_stop(uint32_t max_ms)
{
  uint32_t t0 = HAL_GetTick();
  int16_t v = 0;
  uint8_t cnt = 0U;

  zdt_set_addr(4U);
  while ((HAL_GetTick() - t0) < max_ms)
  {
    if (ZDT_ReadSpeed(&v) == ZDT_OK && v >= -5 && v <= 5)
    {
      if (++cnt >= 3U)
      {
        break;
      }
    }
    else
    {
      cnt = 0U;
    }
    HAL_Delay(5U);
  }
}

void ZDT_SpeedTest_Rest_Run(void)
{
  mec_t geom;
  uint8_t k;

  geom.R = MISSION_WHEEL_R_M;
  geom.lx = MISSION_LX_M;
  geom.ly = MISSION_LY_M;

  zdt_set_checksum_fixed(0x6BU);
  g_zdt_rest_done = 0U;
  DBG_Print("\r\n[rest] from-standstill ramp test\r\n");

  send_zero(&geom, 2U); /* 使能 + 0 速 */
  wait_stop(3000U);

  for (k = 0U; k < (uint8_t)REST_N; k++)
  {
    uint8_t ci = k_rest_idx[k];
    uint32_t seq;
    uint32_t i;
    uint8_t got = 0U;
    uint8_t f_sp[64];
    uint16_t len_sp = 0U;
    uint8_t frame_ok;

    send_zero(&geom, 1U);
    wait_stop(3000U);

    seq = s_cap_seq;
    Actuator_WheelVel(&geom, k_in[ci].vx, k_in[ci].vy, k_in[ci].w);
    for (i = 0U; i < 800U && got < 1U; i++)
    {
      Actuator_Poll();
      if (s_cap_seq != seq)
      {
        if (s_cap_len == 37U)
        {
          memcpy(f_sp, (const void *)s_cap, s_cap_len);
          len_sp = s_cap_len;
        }
        got++;
        seq = s_cap_seq;
      }
      HAL_Delay(1U);
    }
    for (i = 0U; i < 20U && UART1_TxReady() == 0U; i++)
    {
      HAL_Delay(1U);
    }

    frame_ok = (len_sp == 37U) ? frame_is_speed(f_sp, len_sp, ci) : 0U;
    measure_speed(k_rpm[ci][3], k_dir[ci][3], &g_zdt_rest_case[k]);
    g_zdt_rest_case[k].frame_ok = (uint32_t)frame_ok;
    g_zdt_rest_case[k].cmd_dir = (uint32_t)k_dir[ci][3];
    g_zdt_rest_case[k].cmd_rpm = (uint32_t)k_rpm[ci][3];
    g_zdt_rest_case[k].frame_len = (uint32_t)len_sp;
    memset(g_zdt_rest_case[k].frame, 0, sizeof(g_zdt_rest_case[k].frame));
    if (len_sp <= (uint16_t)sizeof(g_zdt_rest_case[k].frame))
    {
      memcpy(g_zdt_rest_case[k].frame, f_sp, len_sp);
    }
    g_zdt_rest_case[k].pass =
        (uint32_t)((frame_ok != 0U && g_zdt_rest_case[k].speed_ok != 0U) ? 1U : 0U);

    DBG_Printf("[rest] k%u tgt=%d/%u first=%lu t90=%lu t95=%lu in5=%lu ms "
               "final=%ld err=%ldpermil fr=%u\r\n",
               (unsigned)k, (int)((k_dir[ci][3] != 0U) ? -(int)k_rpm[ci][3]
                                                       : (int)k_rpm[ci][3]),
               (unsigned)k_rpm[ci][3],
               (unsigned long)g_zdt_rest_case[k].t_first_ms,
               (unsigned long)g_zdt_rest_case[k].t90_ms,
               (unsigned long)g_zdt_rest_case[k].t95_ms,
               (unsigned long)g_zdt_rest_case[k].t_in5_ms,
               (long)g_zdt_rest_case[k].final_rpm,
               (long)g_zdt_rest_case[k].err_permille, (unsigned)frame_ok);
  }

  zdt_set_addr(4U);
  (void)ZDT_Stop(0U);
  g_zdt_rest_done = 1U;
  DBG_Print("[rest] done\r\n");
}

#else /* ZDT_SPEED_TEST == 0 */

void ZDT_SpeedTest_Run(void)
{
}

void ZDT_SpeedTest_OnFrame(const uint8_t *frame, uint16_t len)
{
  (void)frame;
  (void)len;
}

#endif /* ZDT_SPEED_TEST */
