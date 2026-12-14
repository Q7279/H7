/**
 * @file vision_link.c
 * @brief 视觉串口帧解析：`<T任务码>` / `<Vdx,dy,dyaw>` → 回调
 *
 * 设计：ISR 只做字节组帧（`<`…`>`），完整帧放进单缓冲并置 ready；
 * 主循环 VisionLink_Poll() 取走并分发。ISR 在 ready=1 时不覆盖缓冲，
 * 因此不需要临界区（两帧间隔通常 ≥ 10 ms，主循环足够快）。
 */
#include "vision_link.h"

#include <stdlib.h>
#include <string.h>

static char s_work[VISION_FRAME_MAX];    /* ISR 组帧缓冲 */
static char s_pending[VISION_FRAME_MAX]; /* 已完整、等主循环取 */
static uint8_t s_work_len;
static uint8_t s_pending_len;
static uint8_t s_started;
static volatile uint8_t s_ready;
static vision_link_handlers_t s_handlers;
static uint32_t s_ok;
static uint32_t s_bad;


/** 跳过一个分隔符（逗号/分号/空格） */
static char *skip_sep(char *p)
{
  while (*p == ',' || *p == ';' || *p == ' ' || *p == '\t')
  {
    p++;
  }
  return p;
}

/** 解析 "dx,dy,dyaw"（整数；mm / mm / 0.001 rad） */
static uint8_t parse_offset(char *p, float *dx_m, float *dy_m, float *dyaw_rad)
{
  char *end = p;
  long v[3];
  uint8_t i;

  for (i = 0U; i < 3U; i++)
  {
    p = skip_sep(p);
    v[i] = strtol(p, &end, 10);
    if (end == p)
    {
      return 0U;
    }
    p = end;
  }

  *dx_m = (float)v[0] * 0.001f;
  *dy_m = (float)v[1] * 0.001f;
  *dyaw_rad = (float)v[2] * 0.001f;
  return 1U;
}

/** 解析目标帧 "类别,x,y"：类别支持 0~5，或 NUM1~NUM3 映射为 6~8 */
static uint8_t parse_target(char *p, uint8_t *cat, int16_t *x, int16_t *y)
{
  char *end = p;
  long v[2];
  uint8_t i;

  p = skip_sep(p);
  if ((p[0] == 'N' || p[0] == 'n') && (p[1] == 'U' || p[1] == 'u')
      && (p[2] == 'M' || p[2] == 'm'))
  {
    long n = strtol(p + 3, &end, 10);
    if ((end == (p + 3)) || (n < 1) || (n > 3))
    {
      return 0U;
    }
    *cat = (uint8_t)(5 + n);
    p = end;
  }
  else
  {
    long n = strtol(p, &end, 10);
    if ((end == p) || (n < 0) || (n > 5))
    {
      return 0U;
    }
    *cat = (uint8_t)n;
    p = end;
  }

  for (i = 0U; i < 2U; i++)
  {
    p = skip_sep(p);
    v[i] = strtol(p, &end, 10);
    if (end == p)
    {
      return 0U;
    }
    p = end;
  }

  *x = (int16_t)v[0];
  *y = (int16_t)v[1];
  return 1U;
}

/** 分发一帧；返回 1=已处理 */
static uint8_t vision_dispatch(char *frame, uint8_t len)
{
  char *payload = &frame[1];

  if (len == 0U)
  {
    s_bad++;
    return 0U;
  }

  if (frame[0] == 'T')
  {
    if (s_handlers.on_task != 0)
    {
      s_handlers.on_task(payload);
    }
    s_ok++;
    return 1U;
  }

  if (frame[0] == 'V')
  {
    float dx, dy, dyaw;

    if (parse_offset(payload, &dx, &dy, &dyaw) == 0U)
    {
      s_bad++;
      return 0U;
    }
    if (s_handlers.on_offset != 0)
    {
      s_handlers.on_offset(dx, dy, dyaw);
    }
    s_ok++;
    return 1U;
  }

  if (frame[0] == 'G' || frame[0] == 'P')   /* G=颜色物块；P=NUM 图标，解析后同走 on_target */
  {
    uint8_t cat;
    int16_t tx, ty;

    if (parse_target(payload, &cat, &tx, &ty) == 0U)
    {
      s_bad++;
      return 0U;
    }
    if (s_handlers.on_target != 0)
    {
      s_handlers.on_target(cat, tx, ty);
    }
    s_ok++;
    return 1U;
  }

  s_bad++;
  return 0U;
}

void VisionLink_Init(void)
{
  memset(s_work, 0, sizeof(s_work));
  memset(s_pending, 0, sizeof(s_pending));
  memset(&s_handlers, 0, sizeof(s_handlers));
  s_work_len = 0U;
  s_pending_len = 0U;
  s_started = 0U;
  s_ready = 0U;
  s_ok = 0U;
  s_bad = 0U;
}

void VisionLink_SetHandlers(const vision_link_handlers_t *handlers)
{
  if (handlers == 0)
  {
    memset(&s_handlers, 0, sizeof(s_handlers));
    return;
  }
  s_handlers = *handlers;
}

void VisionLink_OnByte(uint8_t byte)
{
  if (byte == (uint8_t)'<')
  {
    s_work_len = 0U;
    s_started = 1U;
    return;
  }

  if (byte == (uint8_t)'>' && s_started != 0U)
  {
    if (s_ready == 0U)
    {
      memcpy(s_pending, s_work, (size_t)s_work_len);
      s_pending[s_work_len] = '\0';
      s_pending_len = s_work_len;
      s_ready = 1U;
    }
    s_started = 0U;
    return;
  }

  if (s_started != 0U && s_work_len < (VISION_FRAME_MAX - 1U))
  {
    s_work[s_work_len] = (char)byte;
    s_work_len++;
  }
}

uint8_t VisionLink_Poll(void)
{
  char frame[VISION_FRAME_MAX];
  uint8_t len;

  if (s_ready == 0U)
  {
    return 0U;
  }

  len = s_pending_len;
  memcpy(frame, s_pending, (size_t)len + 1U);
  s_ready = 0U;

  (void)vision_dispatch(frame, len);
  return 1U;
}

void VisionLink_GetStats(uint32_t *ok, uint32_t *bad)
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
