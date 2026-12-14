/**
 * @file shijue.c
 * @brief 视觉目标缓存：按类别保存最新坐标，超时自动失效
 *
 * 摄像头约 0.5s 一轮，每个目标一包且会重复发送，无目标时不发，
 * 所以主控必须自己判过期，否则会拿旧坐标去控制。
 */
#include "shijue.h"

#include "main.h"
#include "vision_link.h"

typedef struct
{
    int16_t  x;
    int16_t  y;
    uint32_t ms;
    uint8_t  you;
} SJ_OBJ;

static SJ_OBJ s_obj[SJ_CAT_SHU];

/* 调试观测变量 */
volatile uint8_t  sj_kan_cat = 0U;
volatile int16_t  sj_kan_x   = 0;
volatile int16_t  sj_kan_y   = 0;
volatile uint8_t  sj_kan_you = 0U;

/* 接收统计：不管类别合不合法，先记下来，便于判断串口到底有没有数据 */
volatile uint32_t sj_rx_shu  = 0U;
volatile uint8_t  sj_rx_cat  = 0xFFU;
volatile int16_t  sj_rx_x    = 0;
volatile int16_t  sj_rx_y    = 0;

void Shijue_Init(void)
{
    Shijue_Qing();
}

void Shijue_Qing(void)
{
    uint8_t i;

    for (i = 0U; i < SJ_CAT_SHU; i++)
    {
        s_obj[i].x = 0;
        s_obj[i].y = 0;
        s_obj[i].ms = 0U;
        s_obj[i].you = 0U;
    }
}

/* VisionLink 回调：收到一包 <G,类别,x,y> */
void Shijue_OnTarget(uint8_t cat, int16_t x, int16_t y)
{
    sj_rx_shu++;
    sj_rx_cat = cat;
    sj_rx_x   = x;
    sj_rx_y   = y;

    if (cat >= SJ_CAT_SHU)
    {
        return;
    }
    s_obj[cat].x = x;
    s_obj[cat].y = y;
    s_obj[cat].ms = HAL_GetTick();
    s_obj[cat].you = 1U;
}

uint8_t Shijue_Xinshi(uint8_t cat, uint32_t now)
{
    if ((cat >= SJ_CAT_SHU) || (s_obj[cat].you == 0U))
    {
        return 0U;
    }
    return ((uint32_t)(now - s_obj[cat].ms) < SJ_GUOQI_MS) ? 1U : 0U;
}

uint8_t Shijue_Qu(uint8_t cat, int16_t *x, int16_t *y)
{
    if (Shijue_Xinshi(cat, HAL_GetTick()) == 0U)
    {
        return 0U;
    }
    if (x != 0)
    {
        *x = s_obj[cat].x;
    }
    if (y != 0)
    {
        *y = s_obj[cat].y;
    }
    return 1U;
}

/* 同 Shijue_Qu，额外输出该帧的接收时刻，供主控判断是否为新帧 */
uint8_t Shijue_Qu_Frame(uint8_t cat, int16_t *x, int16_t *y, uint32_t *ms)
{
    if (Shijue_Xinshi(cat, HAL_GetTick()) == 0U)
    {
        return 0U;
    }
    if (x != 0)
    {
        *x = s_obj[cat].x;
    }
    if (y != 0)
    {
        *y = s_obj[cat].y;
    }
    if (ms != 0)
    {
        *ms = s_obj[cat].ms;
    }
    return 1U;
}
