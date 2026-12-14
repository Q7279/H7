/**
 * @file board.c
 * @brief H723Z V2.0 + 拓展板 V2.0 的板级初始化
 *
 * 当前只做心跳 LED（PB2）；UART/SPI/TIM/EXTI 的板级初始化按迁移阶段加在
 * Board_Init() 里，具体引脚以 board_pins.h 为准。
 */
#include "board.h"

#include "board_pins.h"
#include "bsp_delay.h"
#include "ctrl_tick.h"
#include "dbg.h"
#include "nav_cfg.h"
#include "pose_link.h"
#include "usart.h"
#include "vision_link.h"
#include "zdt_bus_test.h"

/** 心跳 LED：PB2，推挽输出，上电默认灭 */
static void Board_HeartbeatInit(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOB_CLK_ENABLE();
  HAL_GPIO_WritePin(HEARTBEAT_LED_GPIO_Port, HEARTBEAT_LED_Pin, GPIO_PIN_RESET);

  gpio.Pin = HEARTBEAT_LED_Pin;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(HEARTBEAT_LED_GPIO_Port, &gpio);
}

void Board_Init(void)
{
  Board_HeartbeatInit();
  BSP_DWT_Init();
  DBG_Init();
  /* USART2 / PD5 / PD6：默认不初始化，留给调试器 UART 直连电机；
   * 打开 ZDT_BUS_TEST 时才启用（PD5/PD6 会离开高阻）。 */
#if (ZDT_BUS_TEST || ZDT_SPEED_TEST || ACTUATOR_ZDT_VEL)
  MX_USART2_UART_Init();
  UART1_Start_Receive_DMA();
#else
  /* USART2 保持关闭，PD5/PD6 高阻 */
#endif
  MX_UART7_UART_Init();
  PoseLink_Init(); /* CN5 姿态链路（F3-Pose）解析器；先清状态再开始收 */
  UART7_Start_Receive_IT();
  MX_USART3_UART_Init();
  VisionLink_Init(); /* CN4 视觉串口解析器；回调在 App_Init 里注册 */
  USART3_Start_Receive_IT();
  MX_USART6_UART_Init();
  HC05_UartStart();
  CtrlTick_Init();
  /* TODO(P5)：接好 PA0 后在这里 Board_StartBtnInit(Mission_StartBtn_Notify); */
}

/* ---- 一键启动 PA0（P5；已写，Board_Init 暂不调用） ---- */

static void (*s_start_cb)(void);

/** EXTI0 中断入口；放 board.c 与 ctrl_tick.c 的 TIM6 处理方式一致 */
void EXTI0_IRQHandler(void)
{
  HAL_GPIO_EXTI_IRQHandler(START_BTN_Pin);
}

/** HAL EXTI 回调：交给注册的一键启动回调（不直接依赖 App） */
void HAL_GPIO_EXTI_Callback(uint16_t GPIO_Pin)
{
  if (GPIO_Pin == START_BTN_Pin && s_start_cb != 0)
  {
    s_start_cb();
  }
}

void Board_StartBtnInit(void (*on_press)(void))
{
  GPIO_InitTypeDef gpio = {0};

  s_start_cb = on_press;

  __HAL_RCC_GPIOA_CLK_ENABLE();
  gpio.Pin = START_BTN_Pin;
  gpio.Mode = GPIO_MODE_IT_FALLING; /* 按下接地 → 下降沿 */
  gpio.Pull = GPIO_PULLUP;
  HAL_GPIO_Init(START_BTN_GPIO_Port, &gpio);

  HAL_NVIC_SetPriority(START_BTN_EXTI_IRQn, 5U, 0U);
  HAL_NVIC_EnableIRQ(START_BTN_EXTI_IRQn);
}
