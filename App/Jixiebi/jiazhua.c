/**
 * @file jiazhua.c
 * @brief 夹爪 270° 位置舵机：目标角 + 斜坡，非阻塞
 *
 * 500us = 0°，2500us = 270°，7.407us/°。
 * 每次只把当前角往目标角挪 JIAZHUA_SUDU*dt，所以不会出现一帧跳到位的甩动。
 */
#include "jiazhua.h"

#include <math.h>

#include "main.h" /* HAL_GetTick */

/* 临时测试开关：0 = 完全不驱动夹爪舵机（PC8 不出 PWM），
   此时 zhangkai/hebi 只记目标、mang() 恒为 0，主流程不会被夹爪拖住。
   测试 42/28/底盘 时用 0；恢复正常夹爪时改回 1。 */
#define JIAZHUA_SHIYONG 1


static float    s_kai    = JIAZHUA_JIAO_KAI;   /* 张开角 ° */
static float    s_bi     = JIAZHUA_JIAO_BI;    /* 闭合角 ° */
static float    s_jiao   = JIAZHUA_JIAO_KAI;   /* 当前角 ° */
static float    s_mubiao = JIAZHUA_JIAO_KAI;   /* 目标角 ° */
static uint32_t s_ms     = 0U;
static uint32_t s_hui_ms = 0U;   /* 回零起始时刻 */
static uint8_t  s_youxiao = 0U;
static uint8_t  s_hui     = 0U;  /* 1 = 还在中位回零阶段 */
static uint16_t s_jizhun  = JIAZHUA_US_JIZHUN;  /* 0° 对应脉宽 us */
static int8_t   s_fx      = JIAZHUA_FANGXIANG;  /* 方向 */

static float jiao_xianfu(float deg)
{
  if (deg < 0.0f) { deg = 0.0f; }
  if (deg > JIAZHUA_JIAO_MAX) { deg = JIAZHUA_JIAO_MAX; }
  return deg;
}

static uint16_t jiao_zhuan_us(float deg)
{
  float us;

  us = (float)s_jizhun + (float)s_fx * jiao_xianfu(deg) * JIAZHUA_US_PER_DU;
  if (us < 500.0f)  { us = 500.0f;  }   /* 任何情况下不越出舵机可识别区间 */
  if (us > 2500.0f) { us = 2500.0f; }
  return (uint16_t)(us + 0.5f);
}

void jiazhua_chushihua(void)
{
  /* 回零：直接站到闭合位（0° = 基准脉宽），不做任何扫动、不动其它通道 */
  s_jiao    = JIAZHUA_JIAO_ZHONG;
  s_mubiao  = s_jiao;
#if (JIAZHUA_SHIYONG != 0)
  Servo_SetPulse(JIAZHUA_TONGDAO, jiao_zhuan_us(s_jiao));
#endif
  s_ms      = HAL_GetTick();
  s_hui_ms  = s_ms;
  s_youxiao = 1U;
  s_hui     = 1U;
}

void jiazhua_zhangkai(void)
{
  s_hui    = 0U;   /* 显式指令优先：取消上电回零的"300ms 后强制回闭合角" */
  s_mubiao = jiao_xianfu(s_kai);
}

void jiazhua_hebi(void)
{
  s_hui    = 0U;   /* 同上：显式闭合也取消回零编排 */
  s_mubiao = jiao_xianfu(s_bi);
}

void jiazhua_poll(void)
{
  uint32_t now;
  float    dt;
  float    cha;
  float    bu;
  float    sudu;
  uint16_t us;


  if (s_youxiao == 0U)
  {
    return;
  }

  now  = HAL_GetTick();

  /* 回零：中位停稳 300ms 后停在闭合角，张开留给底盘转 180° 那一刻 */
  if ((s_hui != 0U) && ((uint32_t)(now - s_hui_ms) >= JIAZHUA_HUI_MS))
  {
    s_hui    = 0U;
    s_mubiao = jiao_xianfu(s_bi);
  }

  dt   = (float)(now - s_ms) / 1000.0f;
  s_ms = now;
  if (dt <= 0.0f)
  {
    return;
  }
  if (dt > 0.1f)
  {
    dt = 0.1f;   /* 主循环卡过也不能一步甩到位 */
  }

  (void)us;
  cha = s_mubiao - s_jiao;
  /* 目标落在闭合位：空程段用快速，距闭合角 15° 以内改用夹紧速度；其余（张开/回中）仍用 JIAZHUA_SUDU */
  if (fabsf(s_mubiao - jiao_xianfu(s_bi)) < 0.5f)
  {
    sudu = (s_jiao > (jiao_xianfu(s_bi) + JIAZHUA_HEBI_KONG_DU)) ? JIAZHUA_HEBI_KONG_SUDU : JIAZHUA_HEBI_SUDU;
  }
  else
  {
    sudu = JIAZHUA_SUDU;
  }
  bu  = sudu * dt;
  if (fabsf(cha) <= bu)
  {
    s_jiao = s_mubiao;
  }
  else
  {
    s_jiao += (cha > 0.0f) ? bu : -bu;
  }

  us = jiao_zhuan_us(s_jiao);
#if (JIAZHUA_SHIYONG != 0)
  if (us != Servo_GetPulse(JIAZHUA_TONGDAO))
  {
    Servo_SetPulse(JIAZHUA_TONGDAO, us);
  }
#endif
}

uint8_t jiazhua_mang(void)
{
#if (JIAZHUA_SHIYONG == 0)
  return 0U;   /* 夹爪不参与：永远算到位，主流程不等待 */
#endif
  if (s_youxiao == 0U)
  {
    return 0U;
  }
  if (s_hui != 0U)   /* 回零过程算忙 */
  {
    return 1U;
  }
  return (fabsf(s_mubiao - s_jiao) > 0.05f) ? 1U : 0U;
}

void jiazhua_she_kai(float deg)
{
  float jiu = s_kai;

  s_kai = jiao_xianfu(deg);
  /* 当前目标就是张开角时，跟着新角走，改完立即能看到效果 */
  if (fabsf(s_mubiao - jiu) <= 0.05f)
  {
    s_mubiao = s_kai;
  }
}

void jiazhua_she_bi(float deg)
{
  float jiu = s_bi;

  s_bi = jiao_xianfu(deg);
  if (fabsf(s_mubiao - jiu) <= 0.05f)
  {
    s_mubiao = s_bi;
  }
}

float jiazhua_du_kai(void)
{
  return s_kai;
}

float jiazhua_du_bi(void)
{
  return s_bi;
}

float jiazhua_du_dangqian(void)
{
  return s_jiao;
}

float jiazhua_du_mubiao(void)
{
  return s_mubiao;
}

uint16_t jiazhua_us_dangqian(void)
{
  return Servo_GetPulse(JIAZHUA_TONGDAO);
}

void jiazhua_she_jizhun(uint16_t us)
{
  if (us < 500U)  { us = 500U;  }
  if (us > 2500U) { us = 2500U; }
  s_jizhun = us;
#if (JIAZHUA_SHIYONG != 0)
  if (s_youxiao != 0U)
  {
    Servo_SetPulse(JIAZHUA_TONGDAO, jiao_zhuan_us(s_jiao));
  }
#endif
}

void jiazhua_she_fangxiang(int8_t fx)
{
  s_fx = (fx < 0) ? -1 : 1;
#if (JIAZHUA_SHIYONG != 0)
  if (s_youxiao != 0U)
  {
    Servo_SetPulse(JIAZHUA_TONGDAO, jiao_zhuan_us(s_jiao));
  }
#endif
}

uint16_t jiazhua_us_jizhun(void)     { return s_jizhun; }
int8_t   jiazhua_du_fangxiang(void)  { return s_fx; }
