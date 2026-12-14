/**
 * @file servo.h
 * @brief TIM3 三路 50 Hz 舵机 PWM（U1–U3：PC6 / PC8 / PC7）
 *
 * 时钟：APB1 定时器时钟 275 MHz；PSC=274 → 1 MHz（1 tick = 1 µs）；
 *       ARR=19999 → 20 ms（50 Hz）；CCR=500~2500 → 0.5~2.5 ms。
 * 通道（扩展板 V2.0，AF2）：
 *   SERVO_1 → PC6 → TIM3_CH1
 *   SERVO_2 → PC8 → TIM3_CH3
 *   SERVO_3 → PC7 → TIM3_CH2
 *
 * 说明：底盘舵机由机械臂阶段机（App/Arm/jixiebi.c）通过 Servo_SetPulse 驱动。
 */
#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>

/* 角度 ↔ 脉宽映射（默认 0~180° ↔ 0.5~2.5ms，可覆盖 180° / 270° 舵机） */
#define SERVO_DEG_MIN 0.0f
#define SERVO_DEG_MAX 180.0f
#define SERVO_PULSE_MIN_US 500U
#define SERVO_PULSE_MID_US 1500U /* 中位 = 90° */
#define SERVO_PULSE_MAX_US 2500U

typedef enum {
  SERVO_1 = 0, /* PC6  TIM3_CH1 */
  SERVO_2,     /* PC8  TIM3_CH3 */
  SERVO_3,     /* PC7  TIM3_CH2 */
  SERVO_NUM
} servo_ch_t;

/** 初始化 TIM3 + 三路 PWM，并把三路都置为中位（90°） */
void Servo_Init(void);

/** 初始化 TIM3 + 三路 PWM，各路上电初始脉宽由调用者给定（避免上电甩中位） */
void Servo_InitUs(const uint16_t chushi[SERVO_NUM]);

/** 直接给脉宽（µs），内部限幅到 [SERVO_PULSE_MIN_US, SERVO_PULSE_MAX_US] */
void Servo_SetPulse(servo_ch_t ch, uint16_t us);

/** 给角度（SERVO_DEG_MIN~SERVO_DEG_MAX），线性换算成脉宽 */
void Servo_SetAngle(servo_ch_t ch, float deg);

/** 三路同时转到同一角度 */
void Servo_SetAllAngle(float deg);

/** 读回当前脉宽（µs） */
uint16_t Servo_GetPulse(servo_ch_t ch);

/** 关闭该路 PWM 输出（省电/释放力矩；部分模拟舵机会轻微抖动） */
void Servo_Disable(servo_ch_t ch);

#endif /* SERVO_H */
