/**
 * @file jiazhua.h
 * @brief 夹爪 270° 位置舵机（2 号口 PC8 / TIM3_CH3 / SERVO_2）
 *
 * 脉宽映射：500us = 0°，2500us = 270°，7.407us/°（与底盘同一套）
 *   位置舵机只认目标角，不再有"转多久"：本模块给目标角，
 *   再按 JIAZHUA_SUDU 斜坡逼近，避免一次跳变把爪子甩出去。
 *
 * 两个角必须现场标定后才能用于比赛（现在是占位值）：
 *   串口 k<int> 改张开角、b<int> 改闭合角，单位 0.1°
 *   例：k300 -> 30.0°，b2100 -> 210.0°；标好后回填下面两个宏。
 *
 * 依赖：TIM3 必须已由 dipan_chushihua() 启动；本模块不改 TIM3 初始化。
 * 用法：zhangkai/hebi 只设目标角并立即返回，由 jiazhua_poll() 非阻塞推进，
 *       调用方用 jiazhua_mang() 判断是否到位。
 */
#ifndef JIAZHUA_H
#define JIAZHUA_H

#include <stdint.h>

#include "servo.h"

/* 夹爪接 2 号口 */
#define JIAZHUA_TONGDAO   SERVO_2

/* 270° 舵机：500~2500us <-> 0~270° */
#define JIAZHUA_US_MIN    500U
#define JIAZHUA_JIAO_MAX  270.0f
#define JIAZHUA_US_PER_DU 7.407f

/* 实测：这只舵机在 500~833us 区间已经顶到机械闭合限位，越给越往里挤。
   所以 0° 不再对应 500us，而是对应现场标定的闭合脉宽 JIAZHUA_US_JIZHUN。
   串口 u<int> 改基准脉宽、z<0/1> 改方向，现场调完再回填下面两个宏。 */
#define JIAZHUA_US_JIZHUN  1300U   /* 0° 对应脉宽 us（闭合位置） */
#define JIAZHUA_FANGXIANG  1       /* +1: 角度大->脉宽大；-1: 角度大->脉宽小 */
#define JIAZHUA_JIAO_KAI  55.0f    /* 张开角 °：全程统一 55（60 顶机械限位），脉宽 1707us */
#define JIAZHUA_JIAO_BI   0.0f     /* 闭合角 ° = 基准脉宽位置 */

/* 上电回零：给闭合位 0°（机械零点）并停在这里，张开由状态 0 在底盘转 180° 时触发。
   位置舵机没有反馈，第一次给电仍可能有一次跳变，给机械零点是已知状态。 */
#define JIAZHUA_JIAO_ZHONG 0.0f    /* 上电回零中位 ° = 闭合位 */
#define JIAZHUA_HUI_MS     300U    /* 中位保持时间 ms */

/* 斜坡角速度 °/s：85°/s，张开 40° 约 0.47s */
#define JIAZHUA_SUDU      85.0f
/* 闭合两段：距闭合角 15° 以上走空程快速，最后 15° 用夹紧速度（最后15°约0.13s） */
#define JIAZHUA_HEBI_KONG_DU   15.0f
#define JIAZHUA_HEBI_KONG_SUDU 260.0f
#define JIAZHUA_HEBI_SUDU      120.0f

/** 上电：到闭合位并停住，等 zhangkai() 再张开 */
void jiazhua_chushihua(void);

/** 目标置为张开角（非阻塞） */
void jiazhua_zhangkai(void);

/** 目标置为闭合角（非阻塞） */
void jiazhua_hebi(void);

/** 推进斜坡，须在主循环周期调用 */
void jiazhua_poll(void);

/** 1 = 还在走，0 = 已到位 */
uint8_t jiazhua_mang(void);

/** 串口标定：改张开/闭合角（°），立即生效 */
void jiazhua_she_kai(float deg);
void jiazhua_she_bi(float deg);
float jiazhua_du_kai(void);
float jiazhua_du_dangqian(void);   /* 当前角 °，调试用 */
float jiazhua_du_mubiao(void);     /* 目标角 °，调试用 */
uint16_t jiazhua_us_dangqian(void);/* 当前脉宽 us，调试用 */
float jiazhua_du_bi(void);

/** 现场调参：基准脉宽（0° 对应的 us，500~2500），立即生效 */
void jiazhua_she_jizhun(uint16_t us);
/** 现场调参：方向 +1/-1，立即生效 */
void jiazhua_she_fangxiang(int8_t fx);
uint16_t jiazhua_us_jizhun(void);
int8_t   jiazhua_du_fangxiang(void);

#endif /* JIAZHUA_H */
