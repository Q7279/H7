/**
 * @file bsp_delay.h
 * @brief DWT 微秒延时（CPU 550 MHz）
 */
#ifndef BSP_DELAY_H
#define BSP_DELAY_H

#include <stdint.h>

void BSP_DWT_Init(void);
void BSP_DelayUs(uint32_t us);

#endif /* BSP_DELAY_H */
