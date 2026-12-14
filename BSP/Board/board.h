/**
 * @file board.h
 * @brief 板级初始化入口（BSP/Board）
 */
#ifndef BOARD_H
#define BOARD_H

void Board_Init(void);

/**
 * @brief 配置 PA0 一键启动键（上拉、下降沿 EXTI0）并注册回调
 * @param on_press 按下时调用；可为 NULL
 * @note 已实现但 **Board_Init 暂不调用**（P5，等硬件接线后打开）
 */
void Board_StartBtnInit(void (*on_press)(void));

#endif /* BOARD_H */
