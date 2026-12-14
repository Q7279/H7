/**
 * @file selftest.c
 * @brief 心跳自检：PB2 每 500 ms 翻转一次（非阻塞）
 */
#include "selftest.h"
#include "board_pins.h"
#include "bsp_delay.h"
#include "dbg.h"

#define HEARTBEAT_INTERVAL_MS 500U
#define TICK_PRINT_INTERVAL_MS 1000U

extern uint8_t __dma_buf_start[];
extern uint8_t __dma_buf_end[];

/* P0.5 验证用：必须落在 .dma_buf（RAM_D2 0x3000xxxx），不能进 DTCM */
static uint8_t s_dma_test_buf[64] __attribute__((section(".dma_buf"), aligned(32)));

static uint32_t s_last_ms;
static uint32_t s_last_print_ms;
static GPIO_PinState s_level;

void Selftest_Init(void)
{
  uint32_t t0;
  uint32_t dt;
  uint32_t expected;

  s_last_ms = HAL_GetTick();
  s_last_print_ms = s_last_ms;
  s_level = GPIO_PIN_RESET;
  HAL_GPIO_WritePin(HEARTBEAT_LED_GPIO_Port, HEARTBEAT_LED_Pin, s_level);

  DBG_Printf("dma_buf=[0x%08lX..0x%08lX) test=0x%08lX\r\n",
             (unsigned long)(uintptr_t)__dma_buf_start,
             (unsigned long)(uintptr_t)__dma_buf_end,
             (unsigned long)(uintptr_t)s_dma_test_buf);

  t0 = DWT->CYCCNT;
  BSP_DelayUs(1000U);
  dt = DWT->CYCCNT - t0;
  expected = 1000U * (SystemCoreClock / 1000000U);
  DBG_Printf("DWT 1000us=%lu cycles (expect %lu)\r\n",
             (unsigned long)dt, (unsigned long)expected);
}

void Selftest_Loop(void)
{
  uint32_t now = HAL_GetTick();

  if ((now - s_last_ms) >= HEARTBEAT_INTERVAL_MS)
  {
    s_last_ms = now;
    s_level = (s_level == GPIO_PIN_RESET) ? GPIO_PIN_SET : GPIO_PIN_RESET;
    HAL_GPIO_WritePin(HEARTBEAT_LED_GPIO_Port, HEARTBEAT_LED_Pin, s_level);
  }

  if ((now - s_last_print_ms) >= TICK_PRINT_INTERVAL_MS)
  {
    s_last_print_ms = now;
    DBG_Printf("tick=%lu\r\n", (unsigned long)now);
  }
}
