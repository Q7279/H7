/**
 * @file mission_taskcode.c
 * @brief 任务码字符串解析与显示
 *
 * 格式：`"CCC+RRR+CCC+RRR"`，四段用 `+` 分隔，每段恰好 3 位数字。
 *   段0/段2：颜色序 1..6（第一/二批）
 *   段1/段3：环序   1..3（第一/二批）
 * 示例：`"452+321+254+312"` → b1 色 4,5,2 环 3,2,1；b2 色 2,5,4 环 3,1,2
 */
#include "mission_taskcode.h"

#include "mission_cfg.h"

#if MISSION_USE_DISPLAY
#include "lcd.h"
#include "OLED.h"
#endif

#include <string.h>

#if MISSION_USE_DISPLAY
/** TFT 上任务码原文用最大号数字显示的起始行（60x108 格子；两行 = y0..215） */
#define MISSION_TASK_BIG_LINE 1U
#endif

/**
 * @brief 解析 3 位数字串到 out[3]
 * @param is_color 1=颜色域 1..6；0=环号域 1..3
 * @return 1=成功；0=非法字符或越界
 */
static uint8_t parse_triplet(const char *p, uint8_t out[3], uint8_t is_color)
{
  uint8_t i;

  for (i = 0; i < 3U; i++)
  {
    if (p[i] < '1' || p[i] > '9')
    {
      return 0U;
    }
    out[i] = (uint8_t)(p[i] - '0');
    if (is_color != 0U)
    {
      if (out[i] < 1U || out[i] > 6U)
      {
        return 0U;
      }
    }
    else
    {
      if (out[i] < 1U || out[i] > 3U)
      {
        return 0U;
      }
    }
  }
  return 1U;
}

/**
 * @brief 解析整场任务串写入 out；成功时 out->ok=1
 * @return 1=格式合法；0=失败（out 已清零）
 */
uint8_t Mission_TaskParse(const char *s, mission_taskcode_t *out)
{
  char buf[32];
  char *seg[4];
  uint8_t n = 0U;
  uint8_t i;
  char *p;

  if (s == 0 || out == 0)
  {
    return 0U;
  }

  memset(out, 0, sizeof(*out));
  strncpy(buf, s, sizeof(buf) - 1U);
  buf[sizeof(buf) - 1U] = '\0';
  strncpy(out->raw, buf, sizeof(out->raw) - 1U);

  /* 按 '+' 切成 4 段（原地改写 buf） */
  p = buf;
  seg[n++] = p;
  while (*p != '\0' && n < 4U)
  {
    if (*p == '+')
    {
      *p = '\0';
      seg[n++] = p + 1;
    }
    p++;
  }
  if (n != 4U)
  {
    return 0U;
  }
  for (i = 0; i < 4U; i++)
  {
    if (strlen(seg[i]) != 3U)
    {
      return 0U;
    }
  }

  if (parse_triplet(seg[0], out->b1.color_seq, 1U) == 0U)
  {
    return 0U;
  }
  if (parse_triplet(seg[1], out->b1.ring_seq, 0U) == 0U)
  {
    return 0U;
  }
  if (parse_triplet(seg[2], out->b2.color_seq, 1U) == 0U)
  {
    return 0U;
  }
  if (parse_triplet(seg[3], out->b2.ring_seq, 0U) == 0U)
  {
    return 0U;
  }

  out->ok = 1U;
  return 1U;
}

/**
 * 显示任务码原文：OLED 第 2 行 + TFT 14mm 大数字（最多两行）。
 * MISSION_USE_DISPLAY=0 时为空实现（P6/P7 未移植）。
 */
void Mission_TaskShow(const mission_taskcode_t *task)
{
#if MISSION_USE_DISPLAY
  char line[17];
  char seg[LCD_COL_MAX_BIG + 1U];
  uint8_t i;
  uint8_t n;
  uint8_t n1;
  uint8_t n2;

  if (task == 0)
  {
    return;
  }

  /* ---- OLED 第 2 行：原文，最多 16 字符 ---- */
  memset(line, ' ', sizeof(line) - 1U);
  line[16] = '\0';
  for (i = 0; i < 16U && task->raw[i] != '\0'; i++)
  {
    line[i] = task->raw[i];
  }
  OLED_ShowString(2, 1, line);

  /* ---- TFT：14mm 大数字（60x108 格子，一行 8 个 = 480px 满宽），最多两行 ----
     例："452+321+254+312" → 第 1 行 "452+321+"，第 2 行 "254+312"。
     先整块擦掉这两行（内容长度不定，不擦会留残影）：480x216 ≈ 1.17s @2MHz，
     只在 ST_READ_QR 解析成功后走一次。 */
  n = (uint8_t)strlen(task->raw);
  if (n > (2U * LCD_COL_MAX_BIG))
  {
    n = (uint8_t)(2U * LCD_COL_MAX_BIG); /* 超出两行的部分不显示 */
  }
  n1 = (n > LCD_COL_MAX_BIG) ? (uint8_t)LCD_COL_MAX_BIG : n;
  n2 = (uint8_t)(n - n1);

  LCD_Fill(0U, (uint16_t)((MISSION_TASK_BIG_LINE - 1U) * LCD_DIGIT_HEIGHT),
           (uint16_t)(LCD_W - 1U),
           (uint16_t)((MISSION_TASK_BIG_LINE + 1U) * LCD_DIGIT_HEIGHT - 1U),
           LCD_WHITE); /* 白底 */

  memcpy(seg, task->raw, n1);
  seg[n1] = '\0';
  LCD_ShowBigString(MISSION_TASK_BIG_LINE, 1U, seg);

  if (n2 > 0U)
  {
    memcpy(seg, task->raw + n1, n2);
    seg[n2] = '\0';
    LCD_ShowBigString((uint8_t)(MISSION_TASK_BIG_LINE + 1U), 1U, seg);
  }
#else
  (void)task; /* OLED/LCD 未移植（P6/P7）：不显示 */
#endif
}

/**
 * @brief 取第 batch 批任务指针
 * @param batch 2 → b2，其它 → b1；task 无效时返回 NULL
 */
const mission_batch_task_t *Mission_TaskBatch(const mission_taskcode_t *task, uint8_t batch)
{
  if (task == 0 || task->ok == 0U)
  {
    return 0;
  }
  return (batch == 2U) ? &task->b2 : &task->b1;
}
