/**
 * @file servo.c
 * @brief TIM3 三路 50 Hz 舵机 PWM（PC6 / PC8 / PC7，AF2）
 *
 * 时钟链：550 MHz → HCLK/APB1 137.5 MHz → TIM3 定时器时钟 275 MHz。
 *   PSC  = 274     → 275 MHz / 275 = 1 MHz（1 tick = 1 µs）
 *   ARR  = 19999   → 20000 tick = 20 ms = 50 Hz
 *   CCR  = 500~2500 → 0.5~2.5 ms（1 µs 步进）
 *
 * 与 F407 差异：引脚 PC6/PC8/PC7（不是 PC6/PB0/PB1）、通道 {CH1,CH3,CH2}、
 *              PSC 由 15 改 274；API/限幅/回中位逻辑不变。
 *
 * 硬件注意：舵机 8.4V 由 U1–U3 独立供电并与 MCU 共地，禁止从板子取电。
 * 说明：底盘舵机由 jixiebi 阶段机按 100°/s 斜坡驱动。
 */
#include "servo.h"

#include "board_pins.h"
#include "main.h"

#define SERVO_PSC 274U   /* 275 MHz / 275 = 1 MHz */
#define SERVO_ARR 19999U /* 20000 tick = 20 ms = 50 Hz */

static TIM_HandleTypeDef s_htim3;
static uint16_t s_pulse[SERVO_NUM];
/* 通道顺序与 SERVO_1/2/3 一致：PC6=CH1、PC8=CH3、PC7=CH2（不是 F407 的 CH1/CH3/CH4） */
static const uint32_t s_oc_ch[SERVO_NUM] = {TIM_CHANNEL_1, TIM_CHANNEL_3, TIM_CHANNEL_2};

/**
 * @brief HAL_TIM_PWM_Init 内部回调：开 TIM3/GPIOC 时钟，配三路 AF2
 * @note 工程没有 tim.c，MSP 在本文件实现（覆盖 HAL 的 __weak 版本）
 */
void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *htim)
{
  GPIO_InitTypeDef gpio = {0};

  if (htim->Instance != TIM3)
  {
    return;
  }

  __HAL_RCC_TIM3_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();

  /* 三路同在 GPIOC，可一次配置；若改到别的口，需拆成多次 HAL_GPIO_Init */
  gpio.Pin = SERVO1_Pin | SERVO2_Pin | SERVO3_Pin;
  gpio.Mode = GPIO_MODE_AF_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW; /* 50 Hz 边沿，不需要高速 */
  gpio.Alternate = GPIO_AF2_TIM3;
  HAL_GPIO_Init(SERVO1_GPIO_Port, &gpio);
}

/** 角度 → 脉宽（限幅 + 四舍五入，单位 µs） */
static uint16_t servo_deg2us(float deg)
{
  float us;

  if (deg < SERVO_DEG_MIN)
  {
    deg = SERVO_DEG_MIN;
  }
  if (deg > SERVO_DEG_MAX)
  {
    deg = SERVO_DEG_MAX;
  }

  us = (float)SERVO_PULSE_MIN_US +
       (deg - SERVO_DEG_MIN) * (float)(SERVO_PULSE_MAX_US - SERVO_PULSE_MIN_US) /
           (SERVO_DEG_MAX - SERVO_DEG_MIN);

  return (uint16_t)(us + 0.5f);
}

void Servo_InitUs(const uint16_t chushi[SERVO_NUM])
{
  TIM_OC_InitTypeDef oc = {0};
  uint8_t i;

  s_htim3.Instance = TIM3;
  s_htim3.Init.Prescaler = SERVO_PSC;
  s_htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
  s_htim3.Init.Period = SERVO_ARR;
  s_htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  s_htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_PWM_Init(&s_htim3) != HAL_OK)
  {
    return;
  }

  oc.OCMode = TIM_OCMODE_PWM1;
  oc.OCPolarity = TIM_OCPOLARITY_HIGH;
  oc.OCFastMode = TIM_OCFAST_DISABLE;

  for (i = 0U; i < (uint8_t)SERVO_NUM; i++)
  {
    oc.Pulse = chushi[i]; /* 初值由调用者给定，第一帧就停在目标位置，避免甩中位 */
    if (HAL_TIM_PWM_ConfigChannel(&s_htim3, &oc, s_oc_ch[i]) != HAL_OK)
    {
      return;
    }
    s_pulse[i] = chushi[i];
    (void)HAL_TIM_PWM_Start(&s_htim3, s_oc_ch[i]);
  }
}

void Servo_Init(void)
{
  static const uint16_t mid[SERVO_NUM] = {
      (uint16_t)SERVO_PULSE_MID_US,
      (uint16_t)SERVO_PULSE_MID_US,
      (uint16_t)SERVO_PULSE_MID_US,
  };

  Servo_InitUs(mid);
}

void Servo_SetPulse(servo_ch_t ch, uint16_t us)
{
  if (s_htim3.Instance != TIM3)
  {
    return; /* TIM3 not started yet: avoid writing through a null Instance */
  }
  if ((uint32_t)ch >= (uint32_t)SERVO_NUM)
  {
    return;
  }
  if (us < SERVO_PULSE_MIN_US)
  {
    us = SERVO_PULSE_MIN_US;
  }
  if (us > SERVO_PULSE_MAX_US)
  {
    us = SERVO_PULSE_MAX_US;
  }

  s_pulse[ch] = us;
  __HAL_TIM_SET_COMPARE(&s_htim3, s_oc_ch[ch], us);
}

void Servo_SetAngle(servo_ch_t ch, float deg)
{
  Servo_SetPulse(ch, servo_deg2us(deg));
}

void Servo_SetAllAngle(float deg)
{
  uint16_t us = servo_deg2us(deg);
  uint8_t i;

  for (i = 0U; i < (uint8_t)SERVO_NUM; i++)
  {
    Servo_SetPulse((servo_ch_t)i, us);
  }
}

uint16_t Servo_GetPulse(servo_ch_t ch)
{
  if ((uint32_t)ch >= (uint32_t)SERVO_NUM)
  {
    return 0U;
  }
  return s_pulse[ch];
}

void Servo_Disable(servo_ch_t ch)
{
  if ((uint32_t)ch >= (uint32_t)SERVO_NUM)
  {
    return;
  }
  (void)HAL_TIM_PWM_Stop(&s_htim3, s_oc_ch[ch]);
}
