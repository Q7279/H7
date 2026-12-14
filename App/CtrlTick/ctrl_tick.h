/**
 * @file ctrl_tick.h
 * @brief 50 ms 控制节拍（TIM6 置位，主循环读清）
 */
#ifndef CTRL_TICK_H
#define CTRL_TICK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

void CtrlTick_Init(void);

/** 自上次调用以来若 TIM 到过则返回 1 并清标志 */
uint8_t CtrlTick_Due(void);

#ifdef __cplusplus
}
#endif

#endif /* CTRL_TICK_H */
