/**
 * @file board_pins.h
 * @brief H723Z V2.0 + 拓展板 V2.0 引脚唯一源（F407 → H723 迁移版）
 *
 * 依据：`D:\硬件资料\ProPrj_STM32H723ZGT6加拓展版V2.0_copy1_2026-11-15.epro2`
 *       （EasyEDA，2026-11-15；原理图网络 + 丝印提取）。
 *
 * 扩展板接口（丝印）：
 *   CN2/CN3/CN6/CN7 : 底盘电机 4× XH2.54-4P，12V/GND/PD5/PD6（USART2）
 *   CN4             : 视觉接口 XH2.54-4P，5V/GND/PB10/PB11（USART3，视觉主用；F407 无视觉驱动，预留）
 *   CN5             : 陀螺仪接口 XH2.54-4P，5V/GND/PE7/PE8（UART7）
 *   CN8/CN9         : 结构电机 2× XH2.54-4P，12V/GND/PC10/PC11（UART4，本次可选）
 *   CN1             : SPI 屏接口 2×13 IDC，5V/GND/PB7/PB8/PB9/PB12/PB13/PB14/PB15（SPI2）
 *   U1/U2/U3        : 舵机 3× XH2.54-3P，8.4V/GND/PC6、PC8、PC7（TIM3 CH1/CH3/CH2）
 *   U4/U5/U6        : 电源 2P，12V、5V、8.4V
 *   H1–H8           : GPIO 扩展/对插排针（PA/PB/PC/PD/PE/PF/PG 引出）
 *
 * 规则：
 *  - 改接线优先改本文件，并同步 docs/PERIPHERALS.md；新代码只引用本文件宏。
 *  - 扩展板已固定专用连接器；不要沿用 F407 的镜像引脚（PB6/PB7、PD8/PD9、SPI1 等已作废）。
 *  - PA13/PA14 = SWD；PA9/PA10 = 调试串口（USART1）；HC05 = USART6 PG14/PG9（H1/H5）。
 *  - 舵机 8.4V、底盘/结构电机 12V、LCD 5V、逻辑 3.3V 由核心板；8.4V 由你处理。
 *  - LCD 控制脚默认已确认：PB12=CS、PB8=DC、PB9=RST、PB7=LED。
 *  - OLED 做但不使用：代码保留，默认 BOARD_OLED_ENABLE=0，不初始化/不调用。
 */
#ifndef BOARD_PINS_H
#define BOARD_PINS_H

#include "stm32h7xx_hal.h"

/* 心跳/自检 LED：PB2，active-high（330Ω → LED → GND）；PB2 在 H3/H7 排针 */
#define HEARTBEAT_LED_Pin        GPIO_PIN_2
#define HEARTBEAT_LED_GPIO_Port  GPIOB

/* 一键启动：PA0，内部上拉，按下接地，下降沿 EXTI0；PA0 在 H2/H6 排针 */
#define START_BTN_Pin            GPIO_PIN_0
#define START_BTN_GPIO_Port      GPIOA
#define START_BTN_EXTI_IRQn      EXTI0_IRQn

/* 调试串口 USART1：PA9=TX / PA10=RX，AF7，115200；H4/H8 排针接 USB-TTL */
#define DBG_UART_TX_Pin          GPIO_PIN_9
#define DBG_UART_TX_GPIO_Port    GPIOA
#define DBG_UART_RX_Pin          GPIO_PIN_10
#define DBG_UART_RX_GPIO_Port    GPIOA

/* CN5 姿态链路（原陀螺口）：PE8=TX / PE7=RX，AF7，460800，IT 收字节；
 * F3-Pose（STM32F3）直接发位姿帧，解析见 BSP/Pose/pose_link.c。 */
#define GYRO_UART_TX_Pin         GPIO_PIN_8
#define GYRO_UART_TX_GPIO_Port   GPIOE
#define GYRO_UART_RX_Pin         GPIO_PIN_7
#define GYRO_UART_RX_GPIO_Port   GPIOE

/* HC05 USART6：PG14=TX / PG9=RX，AF7，115200；DMA1 Stream5/6（H1/H5 排针）
 * CN4/USART3 让给视觉；PA9/PA10 做调试；HC05 放这里。 */
#define HC05_UART_TX_Pin         GPIO_PIN_14
#define HC05_UART_TX_GPIO_Port   GPIOG
#define HC05_UART_RX_Pin         GPIO_PIN_9
#define HC05_UART_RX_GPIO_Port   GPIOG

/* 视觉 USART3（CN4）：PB10=TX / PB11=RX，AF7；视觉主用，F407 无驱动，本次预留 */
#define VISION_UART_TX_Pin       GPIO_PIN_10
#define VISION_UART_TX_GPIO_Port GPIOB
#define VISION_UART_RX_Pin       GPIO_PIN_11
#define VISION_UART_RX_GPIO_Port GPIOB

/* 底盘电机 ZDT USART2（CN2/CN3/CN6/CN7）：PD5=TX / PD6=RX，AF7，115200；DMA1 Stream1/3
 * 4 个 XH2.54-4P 并联在同一总线，电机按地址区分；12V 供电。 */
#define ZDT_UART_TX_Pin          GPIO_PIN_5
#define ZDT_UART_TX_GPIO_Port    GPIOD
#define ZDT_UART_RX_Pin          GPIO_PIN_6
#define ZDT_UART_RX_GPIO_Port    GPIOD

/* 结构电机 UART4（CN8/CN9）：PC10=TX / PC11=RX，AF8，115200；12V
 * 扩展板新增，F407 原工程没有；本次迁移默认不做，预留宏。 */
#define STRUCT_UART_TX_Pin       GPIO_PIN_10
#define STRUCT_UART_TX_GPIO_Port GPIOC
#define STRUCT_UART_RX_Pin       GPIO_PIN_11
#define STRUCT_UART_RX_GPIO_Port GPIOC

/* OLED 做但不使用：PF0=SCL / PF1=SDA（H2/H6 排针）；默认 BOARD_OLED_ENABLE=0，
 * 不初始化/不调用；需要时改 1 并在 App_Init/Selftest 调用。 */
#ifndef BOARD_OLED_ENABLE
#define BOARD_OLED_ENABLE        0
#endif
#define OLED_SCL_Pin             GPIO_PIN_0
#define OLED_SCL_GPIO_Port       GPIOF
#define OLED_SDA_Pin             GPIO_PIN_1
#define OLED_SDA_GPIO_Port       GPIOF

/* SPI 屏 CN1（2×13 IDC）：SPI2 PB13=SCK，PB15=MOSI，PB14=MISO，AF5
 * 控制脚默认（已确认）：PB12=CS，PB8=DC，PB9=RST，PB7=LED/背光。
 * 若实物排线不同，只改宏，不动 lcd.c 逻辑。 */
#define LCD_SCK_Pin              GPIO_PIN_13
#define LCD_SCK_GPIO_Port        GPIOB
#define LCD_MOSI_Pin             GPIO_PIN_15
#define LCD_MOSI_GPIO_Port       GPIOB
#define LCD_MISO_Pin             GPIO_PIN_14
#define LCD_MISO_GPIO_Port       GPIOB
#define LCD_CS_Pin               GPIO_PIN_12
#define LCD_CS_GPIO_Port         GPIOB
#define LCD_DC_Pin               GPIO_PIN_8
#define LCD_DC_GPIO_Port         GPIOB
#define LCD_RST_Pin              GPIO_PIN_9
#define LCD_RST_GPIO_Port        GPIOB
#define LCD_LED_Pin              GPIO_PIN_7
#define LCD_LED_GPIO_Port        GPIOB

/* TIM3 三路 50 Hz 舵机（U1/U2/U3，8.4V）：
 *   SERVO1 → PC6 → TIM3_CH1
 *   SERVO2 → PC8 → TIM3_CH3
 *   SERVO3 → PC7 → TIM3_CH2
 * 注意：不是 F407 的 PC6/PB0/PB1；PB0/PB1 现在是空闲的。 */
#define SERVO1_Pin               GPIO_PIN_6
#define SERVO1_GPIO_Port         GPIOC
#define SERVO2_Pin               GPIO_PIN_8
#define SERVO2_GPIO_Port         GPIOC
#define SERVO3_Pin               GPIO_PIN_7
#define SERVO3_GPIO_Port         GPIOC

#endif /* BOARD_PINS_H */
