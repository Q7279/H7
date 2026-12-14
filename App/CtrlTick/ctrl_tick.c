/**
 * @file ctrl_tick.c
 * @brief TIM6 50 ms 控制节拍（只置位，主循环 CtrlTick_Due 读清）
 *
 * H723: TIM6 时钟 275 MHz；PSC=27499 → 10 kHz；ARR=499 → 20 Hz = 50 ms。
 */
#include "ctrl_tick.h"
#include "main.h"

static TIM_HandleTypeDef s_htim6;
static volatile uint8_t s_due;

void CtrlTick_Init(void)
{
  __HAL_RCC_TIM6_CLK_ENABLE();

  s_htim6.Instance = TIM6;
  s_htim6.Init.Prescaler = 27499U;
  s_htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  s_htim6.Init.Period = 499U;
  s_htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&s_htim6) != HAL_OK)
  {
    return;
  }

  HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 3, 0);
  HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);

  s_due = 0U;
  (void)HAL_TIM_Base_Start_IT(&s_htim6);
}

uint8_t CtrlTick_Due(void)
{
  uint8_t d = s_due;
  s_due = 0U;
  return d;
}

void TIM6_DAC_IRQHandler(void)
{
  if (__HAL_TIM_GET_FLAG(&s_htim6, TIM_FLAG_UPDATE) != RESET)
  {
    if (__HAL_TIM_GET_IT_SOURCE(&s_htim6, TIM_IT_UPDATE) != RESET)
    {
      __HAL_TIM_CLEAR_IT(&s_htim6, TIM_IT_UPDATE);
      s_due = 1U;
    }
  }
}
