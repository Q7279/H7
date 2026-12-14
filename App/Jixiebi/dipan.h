/**
 * @file dipan.h
 * @brief 底盘舵机（270°，PC6 / SERVO_1）：回零后第一帧停在 0°（500us）
 *
 * 只做初始化，不做自检；转动由 jixiebi 阶段机按斜坡速度控制。
 */
#ifndef DIPAN_H
#define DIPAN_H

#include <stdint.h>


/** 启动 TIM3 三路 PWM：底盘第一帧 500us=0°，夹爪/第三路上电先给 1500us 中位 */
void dipan_chushihua(void);

#endif /* DIPAN_H */
