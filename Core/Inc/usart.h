/**
 * @file usart.h
 * @brief USART1 调试口 + USART2 ZDT 总线的对外 API
 *
 * 句柄只在 usart.c 内 static，头文件不暴露 huart/hdma。
 */
#ifndef USART_H
#define USART_H

#include "stm32h7xx_hal.h"

void MX_USART1_UART_Init(void);
void DBG_UartSend(const uint8_t *data, uint16_t len);

/** 启动 USART1 命令接收（PA10，1 字节中断 + 环形缓冲） */
void UART1_Start_Receive_IT(void);
/** 取一个已收到的命令字节；1=取到，0=空 */
uint8_t UART1_GetByte(uint8_t *out);

void MX_USART2_UART_Init(void);

void MX_UART7_UART_Init(void);
void UART7_Start_Receive_IT(void);
extern volatile uint8_t uart7_rx_byte;
extern volatile uint8_t uart7_rx_flag;

void MX_USART3_UART_Init(void);
void USART3_Start_Receive_IT(void);

void MX_USART6_UART_Init(void);
#define HC05_RX_BUF_SIZE 256U
#define HC05_TX_BUF_SIZE 160U
extern uint8_t HC05_DMA_RX_BUF[HC05_RX_BUF_SIZE];
extern volatile uint8_t HC05_DMA_TX_PENDING;
void HC05_UartStart(void);
HAL_StatusTypeDef HC05_UartSend(const uint8_t *data, uint16_t len);

#define UART1_RX_BUF_SIZE 256U
#define UART1_TX_BUF_SIZE 256U

extern volatile uint8_t  uart1_rx_flag;
extern volatile uint16_t uart1_rx_len;
extern uint8_t uart1_rx_buf[UART1_RX_BUF_SIZE];

HAL_StatusTypeDef UART1_DMA_Send(const uint8_t *data, uint16_t len);
HAL_StatusTypeDef UART1_DMA_SendString(const char *s);
uint8_t UART1_TxReady(void);
void UART1_Start_Receive_DMA(void);

#endif /* USART_H */
