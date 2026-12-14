/**
 * @file zhuangpan.h
 * @brief 底盘转盘舵机：3 槽 x 120 度，带斜坡（SERVO_3 / PC7 / TIM3_CH2）
 *
 * 槽位：槽 A = 0 度（611us）、槽 B = 120 度（1500us）、槽 C = 240 度（2389us），回零回 A
 * 机械臂放完一件 -> Zhuangpan_Next()，下一个空槽转到正下方。
 * 斜坡 17ms 走 1 度（约 59 度/秒）：120 度约 2s，240 度约 4s，避免甩飞物体。
 * 注意：位置舵机只有三档，第 2 次放物后是反向 240 度，属正常。
 */
#ifndef ZHUANGPAN_H
#define ZHUANGPAN_H

#include <stdint.h>

#define ZP_CAO_SHU 3U

/* 1 = 上电只测转盘（不跑机械臂）；验证完改 0 */
#define ZP_ZICE 0U

void Zhuangpan_Init(void);
void Zhuangpan_Goto(uint8_t cao);
void Zhuangpan_Next(void);
void Zhuangpan_Home(void);
void Zhuangpan_Poll(void);
uint8_t Zhuangpan_Mang(void);
uint8_t Zhuangpan_GetCao(void);
float Zhuangpan_GetDu(void);

#endif /* ZHUANGPAN_H */
