/**
 * @file usart.c
 * @brief USART1 调试口 + USART2 ZDT 物理层
 *
 * USART1：PA9=TX / PA10=RX，115200，阻塞发送（日志）。
 * USART2：PD5=TX / PD6=RX，115200，DMA1 Stream1 RX / Stream3 TX，IDLE 收包。
 *
 * huart1/huart2/hdma_* 全部 static；头文件只暴露 UART1_* API 和缓冲区。
 */
#include "usart.h"

#include "board_pins.h"
#include "main.h"
#include "pose_link.h"
#include "vision_link.h"
#include "zdt_protocol.h"

#include <string.h>

static UART_HandleTypeDef huart1;
static UART_HandleTypeDef huart2;
static UART_HandleTypeDef huart7;
static UART_HandleTypeDef huart3;
static UART_HandleTypeDef huart6;
static volatile uint8_t uart3_rx_byte;
static DMA_HandleTypeDef hdma_usart2_rx;
static DMA_HandleTypeDef hdma_usart2_tx;
static DMA_HandleTypeDef hdma_usart6_rx;
static DMA_HandleTypeDef hdma_usart6_tx;

uint8_t uart1_rx_buf[UART1_RX_BUF_SIZE]
    __attribute__((section(".dma_buf"), aligned(32)));
static uint8_t uart1_tx_buf[UART1_TX_BUF_SIZE]
    __attribute__((section(".dma_buf"), aligned(32)));
volatile uint8_t  uart1_rx_flag;
volatile uint16_t uart1_rx_len;

uint8_t HC05_DMA_RX_BUF[HC05_RX_BUF_SIZE]
    __attribute__((section(".dma_buf"), aligned(32)));
static uint8_t hc05_tx_buf[HC05_TX_BUF_SIZE]
    __attribute__((section(".dma_buf"), aligned(32)));
volatile uint8_t HC05_DMA_TX_PENDING;

volatile uint8_t uart7_rx_byte;
volatile uint8_t uart7_rx_flag;

/* USART1（无线调试串口）命令接收：1 字节中断 + 128 字节环形缓冲 */
static volatile uint8_t uart1_cmd_byte;
static volatile uint8_t s_cmd_ring[128];
static volatile uint8_t s_cmd_head;
static volatile uint8_t s_cmd_tail;

void UART1_Start_Receive_IT(void)
{
  HAL_NVIC_SetPriority(USART1_IRQn, 5U, 0U);
  HAL_NVIC_EnableIRQ(USART1_IRQn);
  (void)HAL_UART_Receive_IT(&huart1, (uint8_t *)&uart1_cmd_byte, 1U);
}

uint8_t UART1_GetByte(uint8_t *out)
{
  if (out == NULL || s_cmd_tail == s_cmd_head)
  {
    return 0U;
  }
  *out = s_cmd_ring[s_cmd_tail];
  s_cmd_tail = (uint8_t)((s_cmd_tail + 1U) & 0x7FU);
  return 1U;
}

void USART1_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart1);
}

void DBG_UartSend(const uint8_t *data, uint16_t len)
{
  if (data == NULL || len == 0U)
  {
    return;
  }
  HAL_UART_Transmit(&huart1, data, len, 100U);
}

void MX_USART1_UART_Init(void)
{
  huart1.Instance = USART1;
  huart1.Init = (UART_InitTypeDef){
    .BaudRate = 115200,
    .WordLength = UART_WORDLENGTH_8B,
    .StopBits = UART_STOPBITS_1,
    .Parity = UART_PARITY_NONE,
    .Mode = UART_MODE_TX_RX,
    .HwFlowCtl = UART_HWCONTROL_NONE,
    .OverSampling = UART_OVERSAMPLING_8,
    .OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE,
  };
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
}

void MX_USART2_UART_Init(void)
{
  huart2.Instance = USART2;
  huart2.Init = (UART_InitTypeDef){
    .BaudRate = 115200,
    .WordLength = UART_WORDLENGTH_8B,
    .StopBits = UART_STOPBITS_1,
    .Parity = UART_PARITY_NONE,
    .Mode = UART_MODE_TX_RX,
    .HwFlowCtl = UART_HWCONTROL_NONE,
    .OverSampling = UART_OVERSAMPLING_16,
    .OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE,
  };
  huart2.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
}

void MX_UART7_UART_Init(void)
{
  huart7.Instance = UART7;
  huart7.Init = (UART_InitTypeDef){
    .BaudRate = 460800, /* CN5 姿态链路：F3-Pose 460800/8N1（原陀螺口 115200） */
    .WordLength = UART_WORDLENGTH_8B,
    .StopBits = UART_STOPBITS_1,
    .Parity = UART_PARITY_NONE,
    .Mode = UART_MODE_TX_RX,
    .HwFlowCtl = UART_HWCONTROL_NONE,
    .OverSampling = UART_OVERSAMPLING_16,
    .OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE,
  };
  huart7.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

  if (HAL_UART_Init(&huart7) != HAL_OK)
  {
    Error_Handler();
  }
}

void UART7_Start_Receive_IT(void)
{
  (void)HAL_UART_Receive_IT(&huart7, (uint8_t *)&uart7_rx_byte, 1U);
}

void MX_USART3_UART_Init(void)
{
  huart3.Instance = USART3;
  huart3.Init = (UART_InitTypeDef){
    .BaudRate = VISION_BAUD, /* CN4 视觉串口：任务码 + 视觉偏差 */
    .WordLength = UART_WORDLENGTH_8B,
    .StopBits = UART_STOPBITS_1,
    .Parity = UART_PARITY_NONE,
    .Mode = UART_MODE_TX_RX,
    .HwFlowCtl = UART_HWCONTROL_NONE,
    .OverSampling = UART_OVERSAMPLING_16,
    .OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE,
  };
  huart3.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
}

void USART3_Start_Receive_IT(void)
{
  (void)HAL_UART_Receive_IT(&huart3, (uint8_t *)&uart3_rx_byte, 1U);
}

void MX_USART6_UART_Init(void)
{
  huart6.Instance = USART6;
  huart6.Init = (UART_InitTypeDef){
    .BaudRate = 115200,
    .WordLength = UART_WORDLENGTH_8B,
    .StopBits = UART_STOPBITS_1,
    .Parity = UART_PARITY_NONE,
    .Mode = UART_MODE_TX_RX,
    .HwFlowCtl = UART_HWCONTROL_NONE,
    .OverSampling = UART_OVERSAMPLING_16,
    .OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE,
  };
  huart6.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;

  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
}

void HC05_UartStart(void)
{
  (void)HAL_UART_Receive_DMA(&huart6, HC05_DMA_RX_BUF, HC05_RX_BUF_SIZE);
}

HAL_StatusTypeDef HC05_UartSend(const uint8_t *data, uint16_t len)
{
  HAL_StatusTypeDef status;

  if (data == NULL || len == 0U || len > HC05_TX_BUF_SIZE)
  {
    return HAL_ERROR;
  }
  if (huart6.gState != HAL_UART_STATE_READY)
  {
    return HAL_BUSY;
  }

  /* DTCM 不能被 DMA 读；先拷到 .dma_buf 的 hc05_tx_buf */
  memcpy(hc05_tx_buf, data, len);
  HC05_DMA_TX_PENDING = 1U;
  status = HAL_UART_Transmit_DMA(&huart6, hc05_tx_buf, len);
  if (status != HAL_OK)
  {
    HC05_DMA_TX_PENDING = 0U;
  }
  return status;
}

uint8_t UART1_TxReady(void)
{
  return (huart2.gState == HAL_UART_STATE_READY) ? 1U : 0U;
}

HAL_StatusTypeDef UART1_DMA_Send(const uint8_t *data, uint16_t len)
{
  uint32_t tickstart;

  if (data == NULL || len == 0U || len > UART1_TX_BUF_SIZE)
  {
    return HAL_ERROR;
  }

  tickstart = HAL_GetTick();
  while (huart2.gState != HAL_UART_STATE_READY)
  {
    if ((HAL_GetTick() - tickstart) > 1000U)
    {
      return HAL_TIMEOUT;
    }
  }

  /* DTCM 不能被 DMA 读；先拷到 .dma_buf 的 uart1_tx_buf */
  memcpy(uart1_tx_buf, data, len);
  return HAL_UART_Transmit_DMA(&huart2, uart1_tx_buf, len);
}

HAL_StatusTypeDef UART1_DMA_SendString(const char *s)
{
  if (s == NULL)
  {
    return HAL_ERROR;
  }
  return UART1_DMA_Send((const uint8_t *)s, (uint16_t)strlen(s));
}

void UART1_Start_Receive_DMA(void)
{
  if (HAL_UARTEx_ReceiveToIdle_DMA(&huart2, uart1_rx_buf, UART1_RX_BUF_SIZE) == HAL_OK)
  {
    if (huart2.hdmarx != NULL)
    {
      __HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);
    }
  }
}

void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart->Instance == USART2)
  {
    uart1_rx_len = Size;
    uart1_rx_flag = 1U;
    if (Size > 0U)
    {
      zdt_uart_on_bytes(uart1_rx_buf, Size);
    }
    UART1_Start_Receive_DMA();
  }
}

void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == UART7)
  {
    uart7_rx_flag = 1U;
    PoseLink_OnByte(uart7_rx_byte); /* CN5：F3-Pose 姿态帧逐字节解析 */
    (void)HAL_UART_Receive_IT(&huart7, (uint8_t *)&uart7_rx_byte, 1U);
  }
  else if (huart->Instance == USART3)
  {
    VisionLink_OnByte(uart3_rx_byte); /* CN4：视觉串口 <> 帧组帧 */
    (void)HAL_UART_Receive_IT(&huart3, (uint8_t *)&uart3_rx_byte, 1U);
  }
  else if (huart->Instance == USART1)
  {
    uint8_t next = (uint8_t)((s_cmd_head + 1U) & 0x7FU);

    if (next != s_cmd_tail)
    {
      s_cmd_ring[s_cmd_head] = uart1_cmd_byte;
      s_cmd_head = next;
    }
    (void)HAL_UART_Receive_IT(&huart1, (uint8_t *)&uart1_cmd_byte, 1U);
  }
}

void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART6)
  {
    HC05_DMA_TX_PENDING = 0U;
  }
}

void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  if (huart->Instance == USART2)
  {
    (void)HAL_UART_AbortReceive(huart);
    UART1_Start_Receive_DMA();
  }
  else if (huart->Instance == UART7)
  {
    (void)HAL_UART_AbortReceive(huart);
    UART7_Start_Receive_IT();
  }
  else if (huart->Instance == USART3)
  {
    (void)HAL_UART_AbortReceive(huart);
    USART3_Start_Receive_IT();
  }
  else if (huart->Instance == USART6)
  {
    (void)HAL_UART_AbortReceive(huart);
    HC05_UartStart();
  }
  else if (huart->Instance == USART1)
  {
    (void)HAL_UART_AbortReceive(huart);
    UART1_Start_Receive_IT();
  }
}

void HAL_UART_MspInit(UART_HandleTypeDef *huart)
{
  GPIO_InitTypeDef gpio = {0};

  if (huart->Instance == USART1)
  {
    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    gpio.Pin = DBG_UART_TX_Pin | DBG_UART_RX_Pin;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(DBG_UART_TX_GPIO_Port, &gpio);
  }
  else if (huart->Instance == USART2)
  {
    __HAL_RCC_USART2_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    gpio.Pin = ZDT_UART_TX_Pin | ZDT_UART_RX_Pin;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(ZDT_UART_TX_GPIO_Port, &gpio);

    hdma_usart2_rx.Instance = DMA1_Stream1;
    hdma_usart2_rx.Init.Request = DMA_REQUEST_USART2_RX;
    hdma_usart2_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_usart2_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart2_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart2_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart2_rx.Init.Mode = DMA_NORMAL;
    hdma_usart2_rx.Init.Priority = DMA_PRIORITY_HIGH;
    hdma_usart2_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    hdma_usart2_rx.Init.FIFOThreshold = DMA_FIFO_THRESHOLD_FULL;
    hdma_usart2_rx.Init.MemBurst = DMA_MBURST_SINGLE;
    hdma_usart2_rx.Init.PeriphBurst = DMA_PBURST_SINGLE;

    if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK)
    {
      Error_Handler();
    }
    __HAL_LINKDMA(huart, hdmarx, hdma_usart2_rx);

    hdma_usart2_tx.Instance = DMA1_Stream3;
    hdma_usart2_tx.Init.Request = DMA_REQUEST_USART2_TX;
    hdma_usart2_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_usart2_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart2_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart2_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart2_tx.Init.Mode = DMA_NORMAL;
    hdma_usart2_tx.Init.Priority = DMA_PRIORITY_MEDIUM;
    hdma_usart2_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    hdma_usart2_tx.Init.FIFOThreshold = DMA_FIFO_THRESHOLD_FULL;
    hdma_usart2_tx.Init.MemBurst = DMA_MBURST_SINGLE;
    hdma_usart2_tx.Init.PeriphBurst = DMA_PBURST_SINGLE;

    if (HAL_DMA_Init(&hdma_usart2_tx) != HAL_OK)
    {
      Error_Handler();
    }
    __HAL_LINKDMA(huart, hdmatx, hdma_usart2_tx);

    HAL_NVIC_SetPriority(USART2_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
    HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
    HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);
  }
  else if (huart->Instance == UART7)
  {
    __HAL_RCC_UART7_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();

    gpio.Pin = GYRO_UART_TX_Pin | GYRO_UART_RX_Pin;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF7_UART7;
    HAL_GPIO_Init(GYRO_UART_TX_GPIO_Port, &gpio);

    HAL_NVIC_SetPriority(UART7_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(UART7_IRQn);
  }
  else if (huart->Instance == USART3)
  {
    __HAL_RCC_USART3_CLK_ENABLE();
    __HAL_RCC_GPIOB_CLK_ENABLE();

    gpio.Pin = VISION_UART_TX_Pin | VISION_UART_RX_Pin;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(VISION_UART_TX_GPIO_Port, &gpio);

    HAL_NVIC_SetPriority(USART3_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART3_IRQn);
  }
  else if (huart->Instance == USART6)
  {
    __HAL_RCC_USART6_CLK_ENABLE();    __HAL_RCC_GPIOG_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    gpio.Pin = HC05_UART_TX_Pin | HC05_UART_RX_Pin;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_PULLUP;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF7_USART6;
    HAL_GPIO_Init(HC05_UART_TX_GPIO_Port, &gpio);

    hdma_usart6_rx.Instance = DMA1_Stream5;
    hdma_usart6_rx.Init.Request = DMA_REQUEST_USART6_RX;
    hdma_usart6_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_usart6_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart6_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart6_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart6_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart6_rx.Init.Mode = DMA_CIRCULAR;
    hdma_usart6_rx.Init.Priority = DMA_PRIORITY_HIGH;
    hdma_usart6_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    hdma_usart6_rx.Init.FIFOThreshold = DMA_FIFO_THRESHOLD_FULL;
    hdma_usart6_rx.Init.MemBurst = DMA_MBURST_SINGLE;
    hdma_usart6_rx.Init.PeriphBurst = DMA_PBURST_SINGLE;

    if (HAL_DMA_Init(&hdma_usart6_rx) != HAL_OK)
    {
      Error_Handler();
    }
    __HAL_LINKDMA(huart, hdmarx, hdma_usart6_rx);

    hdma_usart6_tx.Instance = DMA1_Stream6;
    hdma_usart6_tx.Init.Request = DMA_REQUEST_USART6_TX;
    hdma_usart6_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_usart6_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart6_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart6_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart6_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart6_tx.Init.Mode = DMA_NORMAL;
    hdma_usart6_tx.Init.Priority = DMA_PRIORITY_MEDIUM;
    hdma_usart6_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    hdma_usart6_tx.Init.FIFOThreshold = DMA_FIFO_THRESHOLD_FULL;
    hdma_usart6_tx.Init.MemBurst = DMA_MBURST_SINGLE;
    hdma_usart6_tx.Init.PeriphBurst = DMA_PBURST_SINGLE;

    if (HAL_DMA_Init(&hdma_usart6_tx) != HAL_OK)
    {
      Error_Handler();
    }
    __HAL_LINKDMA(huart, hdmatx, hdma_usart6_tx);

    HAL_NVIC_SetPriority(USART6_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(USART6_IRQn);
    HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
    HAL_NVIC_SetPriority(DMA1_Stream6_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(DMA1_Stream6_IRQn);
  }
}

/* IRQ 放 usart.c，handle 保持 private；stm32h7xx_it.c 不用加 extern */
void USART2_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart2);
}

void DMA1_Stream1_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_usart2_rx);
}

void DMA1_Stream3_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_usart2_tx);
}

void UART7_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart7);
}

void USART3_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart3);
}

void USART6_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart6);
}

void DMA1_Stream5_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_usart6_rx);
}

void DMA1_Stream6_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_usart6_tx);
}
