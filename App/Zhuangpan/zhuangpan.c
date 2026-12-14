/**
 * @file zhuangpan.c
 * @brief 转盘舵机实现：非阻塞斜坡定位
 */
#include "zhuangpan.h"

#include "main.h"
#include "servo.h"

#define ZP_TONG_DAO     SERVO_3      /* PC7 / TIM3_CH2，第三路 */
#define ZP_LING_US      611.0f       /* A 槽＝0 度的脉宽：1500 - 120*7.407（停在行程低端） */
#define ZP_US_PER_DU    7.407f       /* 270 度舵机：2000us / 270 度 */
#define ZP_MEI_DANG_DU  120.0f       /* 槽间距 */
#define ZP_FANGXIANG    1.0f         /* 装反了就改 -1 */
#define ZP_BU_DU        1.0f         /* 每步 1 度（7.4us，大于舵机死区） */
#define ZP_JIAN_GE_MS 14U          /* 每 14ms 走 1 度 = 约 71 度/秒 */
#define ZP_WEN_DING_MS  500U         /* 到位后等物体停稳 */

typedef enum
{
    ZP_ZT_TING = 0,
    ZP_ZT_ZHUAN,
    ZP_ZT_WEN,
} zp_zt_t;

static float    s_dangqian_du;
static float    s_mubiao_du;
static uint8_t  s_cao = 1U;
static uint32_t s_shang_ci_ms;
static uint32_t s_daowei_ms;
static zp_zt_t  s_zt = ZP_ZT_TING;

/* 0 度 = A 槽（611us），槽 A/B/C = 0/120/240 度，对应脉宽 611/1500/2389us，
   均在 500~2500us 内。放料顺序 A->B->C 全是 +120，回零回 A(0 度)。
   注意：C(240) 回 A(0) 是 -240，3 槽跨 240 度、起点即终点，这一段消不掉。 */
static float zp_cao_du(uint8_t cao)
{
    static const float du[ZP_CAO_SHU] = { 0.0f, 120.0f, 240.0f };

    return du[cao % ZP_CAO_SHU];
}

static uint16_t zp_du_us(float du)
{
    float us = ZP_LING_US + ZP_FANGXIANG * du * ZP_US_PER_DU;

    if (us < (float)SERVO_PULSE_MIN_US) { us = (float)SERVO_PULSE_MIN_US; }
    if (us > (float)SERVO_PULSE_MAX_US) { us = (float)SERVO_PULSE_MAX_US; }
    return (uint16_t)(us + 0.5f);
}

void Zhuangpan_Init(void)
{
    s_cao = 0U;
    s_dangqian_du = 0.0f;
    s_mubiao_du = 0.0f;
    s_zt = ZP_ZT_TING;
    Servo_SetPulse(ZP_TONG_DAO, zp_du_us(0.0f));  /* 第一帧 1500us，不甩 */
}

void Zhuangpan_Goto(uint8_t cao)
{
    if (cao >= ZP_CAO_SHU)
    {
        return;
    }
    s_cao = cao;
    s_mubiao_du = zp_cao_du(cao);
    s_shang_ci_ms = HAL_GetTick();
    if (s_mubiao_du == s_dangqian_du)
    {
        s_zt = ZP_ZT_WEN;
        s_daowei_ms = s_shang_ci_ms;
    }
    else
    {
        s_zt = ZP_ZT_ZHUAN;
    }
}

void Zhuangpan_Next(void)
{
    Zhuangpan_Goto((uint8_t)((s_cao + 1U) % ZP_CAO_SHU));
}

void Zhuangpan_Home(void)
{
    Zhuangpan_Goto(0U);      /* 回 0 度 = A 槽 */
}

void Zhuangpan_Poll(void)
{
    uint32_t now = HAL_GetTick();
    float cha;

    switch (s_zt)
    {
    case ZP_ZT_ZHUAN:
        if ((uint32_t)(now - s_shang_ci_ms) >= ZP_JIAN_GE_MS)
        {
            s_shang_ci_ms = now;
            cha = s_mubiao_du - s_dangqian_du;
            if (cha > ZP_BU_DU)
            {
                s_dangqian_du += ZP_BU_DU;
            }
            else if (cha < -ZP_BU_DU)
            {
                s_dangqian_du -= ZP_BU_DU;
            }
            else
            {
                s_dangqian_du = s_mubiao_du;
                s_zt = ZP_ZT_WEN;
                s_daowei_ms = now;
            }
            Servo_SetPulse(ZP_TONG_DAO, zp_du_us(s_dangqian_du));
        }
        break;

    case ZP_ZT_WEN:
        if ((uint32_t)(now - s_daowei_ms) >= ZP_WEN_DING_MS)
        {
            s_zt = ZP_ZT_TING;
        }
        break;

    default:
        break;
    }
}

uint8_t Zhuangpan_Mang(void)
{
    return (s_zt != ZP_ZT_TING) ? 1U : 0U;
}

uint8_t Zhuangpan_GetCao(void)
{
    return s_cao;
}

float Zhuangpan_GetDu(void)
{
    return s_dangqian_du;
}
