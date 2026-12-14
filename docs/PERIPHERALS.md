# H723 外设引脚与代码位置（扩展板 V2.0 最终版）

> 本文件是 H723 迁移项目的引脚/时钟/DMA/供电说明；**唯一引脚源是 `BSP/Board/board_pins.h`**。
> 依据：`D:\硬件资料\ProPrj_STM32H723ZGT6加拓展版V2.0_copy1_2026-11-15.epro2`（EasyEDA，2026-11-15，已确认）。
> 2026-11-19 用户确认：CN1 控制脚用默认；CN4 主要给视觉模块；**调试串口用 USART1 PA9/PA10（用户指定）**；**HC05 改到 USART6 PG14/PG9**；OLED“做但不使用”；结构电机暂不做；舵机 8.4V 由用户处理。
> 旧的“镜像 F407 引脚”表作废。
> **2026-11-20：USART2 当前不初始化**（PD5/PD6 高阻），ZDT 代码暂不启用；恢复见 `H723_PORT_AI_HANDOFF.md` §5。

---

## 1. 扩展板连接器（丝印）

| 连接器 | 丝印 | 类型 | 网络（原理图提取） | 用途 |
|---|---|---|---|---|
| CN2/CN3/CN6/CN7 | 底盘电机接口 | 4× XH2.54-4P | 12V、GND、PD5、PD6 | 4 个底盘电机，同一 USART2 总线 |
| CN4 | 视觉串口（任务码/偏差） | XH2.54-4P | 5V、GND、PB10、PB11 | USART3 115200，`<>` 帧 |
| CN5 | 姿态链路（原陀螺口，接 F3-Pose） | XH2.54-4P | 5V、GND、PE7、PE8 | UART7 460800 |
| CN8/CN9 | 结构电机接口 | 2× XH2.54-4P | 12V、GND、PC10、PC11 | UART4；暂不做 |
| CN1 | SPI 屏接口 | 2×13 IDC（带扣） | 5V、GND、PB7、PB8、PB9、PB12、PB13、PB14、PB15 | SPI2 屏 |
| U1/U2/U3 | 舵机接口 | 3× XH2.54-3P | 8.4V、GND、PC6、PC8、PC7 | TIM3 三路 50 Hz |
| U4/U5/U6 | 电源接口 | 2× XH2.54-2P | 12V、5V、8.4V（各 + GND） | 电源分配 |
| H1–H8 | GPIO 扩展 | 2×16 / 2×12 排针 | PA/PB/PC/PD/PE/PF/PG 全引出 | 对插核心板 + 外接 |

> 电源：舵机 8.4V、底盘/结构电机 12V、模块 5V；逻辑 3.3V 由核心板提供。全部共地。
> H1–H8 是核心板对插/扩展排针；PA9/PA10、PA0、PB2、PF0/PF1、PG14/PG9 等都在排针上。

---

## 2. 软件引脚映射（以 `board_pins.h` 为准）

| 功能 | 引脚 | 外设/AF | 初始化 | 备注 |
|---|---|---|---|---|
| 调试串口 | PA9/PA10 | USART1 AF7 | `MX_USART1_UART_Init()` | 115200；USB-TTL 接 H4/H8 |
| HC05 | PG14/PG9 | USART6 AF7 | `MX_USART6_UART_Init()` | 115200，DMA1 S5/S6；H1/H5 |
| 视觉串口 | PB10/PB11 | USART3 AF7 | `MX_USART3_UART_Init()` | **115200**，IT → `VisionLink` 解析；CN4 |
| 姿态链路（F3-Pose） | PE8/PE7 | UART7 AF7 | `MX_UART7_UART_Init()` | **460800**，IT 逐字节 → `PoseLink_OnByte`；CN5 |
| 底盘电机 ZDT | PD5/PD6 | USART2 AF7 | `MX_USART2_UART_Init()` | 115200，DMA1 S1/S3；CN2/3/6/7 |
| 结构电机（暂不做） | PC10/PC11 | UART4 AF8 | 未实现 | CN8/CN9；本次不纳入 |
| 舵机 1/2/3 | PC6/PC8/PC7 | TIM3 CH1/CH3/CH2 AF2 | `Servo_Init()` | 50 Hz，0.5–2.5 ms；8.4V |
| SPI 屏 | PB13/PB15/PB14 | SPI2 AF5 | `MX_SPI2_Init()` | SCK/MOSI/MISO；CN1 |
| LCD 控制 | PB12/PB8/PB9/PB7 | GPIO | `LCD_Init()` | CS/DC/RST/LED（默认已确认） |
| OLED（做但不使用） | PF0/PF1 | GPIO 开漏软件 I2C | `OLED_Init()`（`BOARD_OLED_ENABLE=0` 不调用） | 代码保留，默认不初始化 |
| 一键启动 | PA0 | EXTI0 下降沿，上拉 | `Board_Init()` | H2/H6 排针 |
| 心跳 LED | PB2 | GPIO 输出 | `Board_Init()` | H3/H7 排针 |
| SWD | PA13/PA14 | — | — | 调试器占用 |

---

## 3. 串口

### 3.1 USART1 — 调试串口（PA9/PA10）
- 115200，8N1；PA9=TX，PA10=RX，AF7。
- 只做阻塞发送（`DBG_Print/DBG_Printf`），不加 DMA；接 USB-TTL 到 H4/H8 排针（PA9/PA10 是你指定的调试口）。

### 3.2 USART6 — HC05（PG14/PG9）
- 115200，8N1；PG14=TX，PG9=RX，AF7。
- DMA：RX `DMA1_Stream5`（Circular），TX `DMA1_Stream6`（Normal）；请求 `DMA_REQUEST_USART6_RX/TX`（71/72）。
- 中断：`USART6_IRQHandler`、`DMA1_Stream5/6_IRQHandler`。
- 缓冲：`HC05_DMA_RX_BUF`、`HC05_DMA_TX_BUF`、`HC05_DMA_TX_PENDING` 放 `.dma_buf`。
- CN4/USART3 = 视觉串口（任务码 + 偏差）；HC05 不做（USART6 空闲）。

### 3.3 USART2 — 底盘电机 ZDT（PD5/PD6）
- 115200，8N1；PD5=TX，PD6=RX，AF7。
- DMA：RX `DMA1_Stream1`（Normal + IDLE），TX `DMA1_Stream3`（Normal）；请求 `DMA_REQUEST_USART2_RX/TX`（43/44）。
- 中断：`USART2_IRQHandler`、`DMA1_Stream1/3_IRQHandler`。
- API：上层仍叫 `UART1_*`（历史名），句柄 `huart2`；`HAL_UARTEx_ReceiveToIdle_DMA` + `HAL_UARTEx_RxEventCallback`。
- 缓冲：`uart1_rx_buf` 放 `.dma_buf`。
- CN2/CN3/CN6/CN7 四个口并联；电机按地址 1..4 区分；12V。

### 3.4 UART7 — F3-Pose 姿态链路（PE7/PE8，CN5）
- **460800**，8N1；PE7=RX，PE8=TX，AF7；F3-Pose（STM32F3）200 Hz 发位姿。
- 帧：`AA 55 | LEN u16 | CRC8(前4B) | 01 | 采样时间 u32 | flags u16 | x i32(0.001mm) | y i32 | yaw u16(0.01°) | CRC16(DATA)`，小端。
- 逐字节 `HAL_UART_Receive_IT`；`HAL_UART_RxCpltCallback` 里喂 `PoseLink_OnByte()`（`BSP/Pose/pose_link.c`）。
- 中断：`UART7_IRQHandler`（在 `Core/Src/usart.c`）→ `HAL_UART_IRQHandler(&huart7)`。
- 无 DMA；若实测丢字节再改循环 DMA + IDLE。
- 原陀螺协议（`0x5A+TYPE+8B+SUM`、115200）不再移植。

### 3.5 USART3 — 视觉串口（PB10/PB11，CN4）
- **115200**，8N1；PB10=TX，PB11=RX，AF7；CN4。
- 帧：`<` PAYLOAD `>`；`<T任务码>`（如 `<T452+321+254+312>`）→ `Mission_SetTaskString`；
  `<Vdx_mm,dy_mm,dyaw_mrad>`（如 `<V12,-3,25>`）→ `Mission_SetVision`（内部换算 m/rad）。
- 逐字节 `HAL_UART_Receive_IT`；中断里组帧，`VisionLink_Poll()` 主循环分发（`BSP/Vision/vision_link.c`）。
- 中断：`USART3_IRQHandler`（`Core/Src/usart.c`）→ `HAL_UART_IRQHandler(&huart3)`。
- 波特率改 `VISION_BAUD`（`vision_link.h`）；未接模块时无影响。

### 3.6 UART4 — 结构电机（PC10/PC11，暂不做）
- 115200，8N1；PC10=TX，PC11=RX，AF8；CN8/CN9；12V。
- 本次不纳入；宏和引脚保留。

---

## 4. 定时器

### 4.1 TIM6 — 50 ms 控制节拍
- APB1 定时器时钟 275 MHz；`PSC=274` → 1 MHz；`ARR=49999` → 50 ms；`TIM6_DAC_IRQn`。
- `App/CtrlTick/ctrl_tick.c` 自包含；中断只置 `s_due`。

### 4.2 TIM3 — 三路 50 Hz 舵机
- 引脚：PC6=CH1，PC8=CH3，PC7=CH2，AF2（不是 F407 的 PC6/PB0/PB1）。
- `PSC=274` → 1 MHz；`ARR=19999` → 20 ms；`CCR=500~2500` → 0.5–2.5 ms。
- 代码：`BSP/Servo/servo.c`；通道顺序 `{CH1, CH3, CH2}`；只回中位，不做 90→30→60。
- 供电 8.4V（U1–U3）；电压/舵机额定由用户处理。

---

## 5. 显示

### 5.1 SPI 屏（CN1，2×13 IDC）
- SPI2：PB13=SCK，PB15=MOSI，PB14=MISO，AF5；Mode 0，软件 NSS，约 2.15 MHz（PLL1Q 275/128）。
- 控制脚（默认已确认）：PB12=CS，PB8=DC，PB9=RST，PB7=LED/背光。
- 5V 供电（CN1 的 5V/GND）；背光电流不要从 GPIO 取。
- 480×320；`LCD_MADCTL=0x28`（MV|BGR）；初始化约 2 s。

### 5.2 OLED（做但不使用，PF0/PF1）
- 代码保留；默认 `BOARD_OLED_ENABLE=0`，`App_Init` 不调用；需要时改 1。
- PF0=SCL，PF1=SDA（H2/H6 排针），软件 I2C，地址 0x78；OLED.c 的 RCC 使能改 GPIOF。
- DWT 微秒延时（2–5 µs），SCL 约 100–250 kHz。

---

## 6. 按键 / 心跳

- PA0：上拉输入，下降沿 EXTI0；`HAL_GPIO_EXTI_Callback` 在 `board.c` 转 App 注册回调。
- PB2：心跳 LED，active-high；接 H3/H7 排针。

---

## 7. DMA / 内存 / 缓存（H7 关键）

- **DTCM（0x20000000）不能被 DMA1/DMA2 访问**；当前 550 链接脚本把 `.data/.bss` 全放 DTCM，DMA 缓冲必须单独放。
- 链接脚本加 `.dma_buf (NOLOAD) : { *(.dma_buf) } >RAM_D2`（0x30000000，32 KB）；缓冲用 `__attribute__((section(".dma_buf")))`。
- 首批缓冲：`uart1_rx_buf`（ZDT/USART2）、`HC05_DMA_RX_BUF`、`HC05_DMA_TX_BUF`、`HC05_DMA_TX_PENDING`（HC05/USART6）。
- H7 DMA：ZDT `DMA_REQUEST_USART2_RX/TX`（S1/S3）；HC05 `DMA_REQUEST_USART6_RX/TX`（S5/S6）；`MX_DMA_Init` 开 DMA1 时钟 + NVIC；FIFO/burst 字段显式填安全值。
- **D-Cache 保持关闭**；以后要开单独评审 MPU/non-cacheable。

---

## 8. 中断 / 回调归属

| 中断/回调 | 文件 | 说明 |
|---|---|---|
| `USART1_IRQHandler` | `stm32h7xx_it.c` | 调试串口（只 TX 可不使能 IRQ） |
| `USART2_IRQHandler` | `stm32h7xx_it.c` | ZDT 底盘电机 |
| `USART3_IRQHandler` | `Core/Src/usart.c` | 视觉串口 |
| `USART6_IRQHandler` | `stm32h7xx_it.c` | HC05 |
| `UART7_IRQHandler` | `Core/Src/usart.c` | 姿态（F3-Pose） |
| `DMA1_Stream1/3_IRQHandler` | `stm32h7xx_it.c` | ZDT RX/TX |
| `DMA1_Stream5/6_IRQHandler` | `stm32h7xx_it.c` | HC05 RX/TX |
| `EXTI0_IRQHandler` | `stm32h7xx_it.c` | PA0 |
| `TIM6_DAC_IRQHandler` | `ctrl_tick.c` | 50 ms 置位 |
| `HAL_UART_RxCpltCallback` | `Core/Src/usart.c` | UART7 → `PoseLink_OnByte`；USART2/6 DMA |
| `HAL_UARTEx_RxEventCallback` / `ErrorCallback` / `TxCpltCallback` | `usart.c` | ZDT（USART2）IDLE / 错误重启 / HC05（USART1）续发 |
| `HAL_TIM_PWM_MspInit` | `servo.c` | TIM3 |
| `HAL_SPI_MspInit` | `spi.c` | SPI2 |
| `HAL_GPIO_EXTI_Callback` | `board.c` | 转 App 注册回调 |

---

## 9. 时钟 / 定时器换算

| 项 | F407 | H723（550 MHz） |
|---|---|---|
| SYSCLK | HSI 16 MHz | HSE 25 MHz → PLL 550 MHz |
| HCLK/AXI | 16 MHz | 275 MHz |
| APB1/2/3/4 | 16 MHz | 137.5 MHz |
| 定时器时钟 | 16 MHz | 275 MHz |
| TIM6 50 ms | PSC 15999 / ARR 49 | PSC 274 / ARR 49999 |
| TIM3 50 Hz | PSC 15 / ARR 19999 | PSC 274 / ARR 19999 |
| SysTick 1 ms | 16 MHz | 550 MHz（CPU 时钟；SystemCoreClock） |
| UART 115200 | 16 MHz | 137.5 MHz（HAL 算 BRR） |
| SPI2 | — | PLL1Q 275/128 ≈ 2.15 MHz（P7 确认） |
| OLED I2C | 20 循环 @16 MHz | DWT 2–5 µs |
| Flash latency | 0 WS | 3 WS（不动） |
| VOS | 1 | 0（不动） |

---

## 10. 供电与电流预算

| 负载 | 供电 | 备注 |
|---|---|---|
| 核心板 H723 @550 MHz | 3.3V（核心板） | 核心板 3.3V 电流可能 100 mA 级；量测 |
| 陀螺/视觉/HC05 | 5V（CN4/CN5/排针） | 模块自身 LDO 到 3.3V |
| SPI 屏 + 背光 | 5V（CN1） | 背光电流大；不要从 GPIO 取 |
| 舵机 ×3 | 8.4V（U1–U3） | 用户确认由他处理 |
| 底盘电机 ×4 | 12V（CN2/3/6/7） | ZDT 驱动器 12V |
| 结构电机 ×2 | 12V（CN8/CN9） | 本次不做 |
| OLED/按键/心跳 | 3.3V | 排针取电，共地 |

- 扩展板电源输出：U4=12V，U5=5V，U6=8.4V（各 + GND）；DC 输入/电池方案由用户处理。
- 全部模块共地；电机/舵机电源不要从核心板 3.3V 取。

---

## 11. 引脚冲突/保留

| 资源 | 状态 |
|---|---|
| PA13/PA14 | SWD，调试器占用 |
| PA9/PA10 | 调试 USART1（H4/H8） |
| PG14/PG9 | HC05 USART6（H1/H5） |
| PB10/PB11 | 视觉串口 USART3（CN4，115200） |
| PD5/PD6 | ZDT 底盘电机（CN2/3/6/7） |
| PE7/PE8 | 姿态链路 UART7（CN5，460800） |
| PC10/PC11 | 结构电机 UART4（CN8/CN9，暂不做） |
| PB13/PB14/PB15 | SPI2 屏（CN1） |
| PB12/PB8/PB9/PB7 | LCD 控制（CN1，默认已确认） |
| PC6/PC7/PC8 | TIM3 舵机（U1–U3） |
| PF0/PF1 | OLED（做但不使用） |
| PA0 / PB2 | 按键 / 心跳（排针） |
| PB0/PB1 | 现在空闲（F407 曾是舵机/小灯） |

---

## 12. 构建 / CubeMX 注意

- 550 工程的 `stm32h7xx_hal_conf.h` 当前没有打开 `HAL_UART/SPI/TIM`；迁移时要打开。
- 驱动源列表缺 `stm32h7xx_hal_uart.c`、`uart_ex.c`、`spi.c`；要补。
- 用户模块加在顶层 `project/CMakeLists.txt` 用户区，CubeMX 重生成不丢。
- 迁移期间不重新生成 CubeMX 外设代码；`.ioc` 只保留已验证 RCC/SYS；引脚以 `board_pins.h` 为准。
- 生成文件用户代码只放 USER CODE 区；重生成前先备份并 diff。

---

## 13. 待确认 / 风险

1. **视觉模块**：CN4/USART3 115200，`<T…>`/`<V…>` 帧；视觉端按此发。
2. **OLED**：做但不使用；`BOARD_OLED_ENABLE=0`，需要时再开。
3. **结构电机**：CN8/CN9、UART4；本次不纳入。
4. **舵机 8.4V**：由用户处理。
5. **电源**：12V/5V/8.4V 来源与电流由用户处理。
6. **CN1 排线**：控制脚默认已确认；若实物不同，只改 `board_pins.h` 宏。
7. **核心板 3.3V 电流**：@550 MHz + 模块，量测是否足够。

---

## 14. 接线/验收清单

- [ ] 扩展板 V2.0 与核心板对插方向/针脚确认。
- [ ] 3.3V/5V/12V/8.4V 实测；共地。
- [ ] CN1 排线（CS/DC/RST/LED/SCK/MOSI/MISO/5V/GND）。
- [ ] CN2/3/6/7 电机地址与 TX/RX 交叉确认。
- [ ] CN5 姿态 TX/RX 交叉、5V/GND（F3-Pose 460800）。
- [ ] CN4 视觉 TX/RX 交叉、5V/GND（115200）。
- [ ] U1–U3 舵机信号/8.4V/GND。
- [ ] USART1 PA9/PA10 调试口接 USB-TTL 可打印。
- [ ] SWD PA13/PA14、BOOT0=0、RST 可用。
