/**
 * @file bsp_delay.c
 * @brief DWT 周期计数器做微秒延时；DWT 用 CPU 时钟（550 MHz）
 *
 * 不依赖 SysTick；不做 D-Cache 操作。P0.5 先给 P1.2/OLED 用。
 */
#include "bsp_delay.h"
#include "stm32h7xx_hal.h"

extern uint32_t SystemCoreClock;

void BSP_DWT_Init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void BSP_DelayUs(uint32_t us)
{
  uint32_t start = DWT->CYCCNT;
  uint32_t cycles = us * (SystemCoreClock / 1000000U);

  while ((DWT->CYCCNT - start) < cycles)
  {
  }
}
