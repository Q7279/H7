/**
 * @file shijue.h
 * @brief 视觉目标缓存：按类别保存最新像素坐标（<G,类别,x,y>）
 */
#ifndef SHIJUE_H
#define SHIJUE_H

#include <stdint.h>

/* 类别：0~5 颜色（黑蓝绿红浅蓝黄），6~8 数字环 NUM1~NUM3 */
#define SJ_CAT_SHU   9U
/* 超过此时间未更新即失效（摄像头约 0.5s 一轮） */
#define SJ_GUOQI_MS  2000U

void    Shijue_Init(void);
void    Shijue_Qing(void);
void    Shijue_OnTarget(uint8_t cat, int16_t x, int16_t y);
uint8_t Shijue_Xinshi(uint8_t cat, uint32_t now);
uint8_t Shijue_Qu(uint8_t cat, int16_t *x, int16_t *y);
uint8_t Shijue_Qu_Frame(uint8_t cat, int16_t *x, int16_t *y, uint32_t *ms);

/* 调试观测：视觉最近一次结果，直接用调试器 Watch 查看，不走串口 */
extern volatile uint8_t  sj_kan_cat;   /* 类别：0~5 颜色，6~8 NUM1~3 */
extern volatile int16_t  sj_kan_x;     /* 偏差 x，px（右正） */
extern volatile int16_t  sj_kan_y;     /* 偏差 y，px（上正） */
extern volatile uint8_t  sj_kan_you;   /* 0=没识别到 1=有数据未对准 2=已对准 */

/* 视觉接收统计（含非法类别），用于排查串口没数据 / 类别对不上 */
extern volatile uint32_t sj_rx_shu;
extern volatile uint8_t  sj_rx_cat;
extern volatile int16_t  sj_rx_x;
extern volatile int16_t  sj_rx_y;

#endif /* SHIJUE_H */
