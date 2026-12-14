# H723 迁移日志

> 配套：`docs/H723_MIGRATION_MASTER_PLAN.md`（总计划）、`docs/CODE_REVIEW_CHECKLIST.md`（整改检查表）。
> 规则：每个子计划一条记录；写清目标/改动/整改清单/行为证据/结论/下一步；没有证据的整改不算完成。

## 0. 快照与备份（P0.1，2026-11-19）

| 项 | 值 |
|---|---|
| 备份目录 | `D:\STM32CubeIDE\_h723_migration_backup\20261119\` |
| 550 工程备份 | `STM32H723-550MHZ-run_pre-migration_20261119.zip`（77,069,536 B，1,911 entries，tar exit=0） |
| F407 源码快照 | `STM32-VScode-chassis_run_source_20261119.zip`（1,843,571 B，155 entries；排除 Drivers/build/.git/backup） |
| F407 哈希清单 | `F407_source_sha256_20261119.csv`（117 files；App/BSP/Core/docs/ToolChain(no build)/.vscode） |
| F407 git 状态 | `F407_git_state_20261119.txt`（HEAD 0efc4ef5c044f55d9d4763f75605274e5e31e788；工作区有未提交修改） |
| 550 源码清单 | `H723_550_source_before_P0.1.csv`（27 files；Core/project(no build)/.vscode） |
| 证据副本 | `docs/F407_SOURCE_MANIFEST_20261119.csv`、`docs/F407_GIT_STATE_20261119.txt` |

> F407 当前工作区是行为参考（不是 git HEAD）；不做 git clean/checkout/commit。迁移前后用哈希清单对比证明未改。

## 1. P0.1 备份 / 基座 / 文档落盘

- **时间**：2026-11-19 15:09–15:17
- **目标**：可回滚起点；把“代码内容整改 + 串口/ZDT 提前”写进文件。
- **动作**：
  1. 备份 550 工程整目录；快照 F407 源码树；生成 SHA256 清单与 git 状态记录。
  2. 建 `BSP/{Board,Servo,OLED,LCD,HC05,Gyro,Selftest}`、`App`、`docs`。
  3. 写 `docs/H723_MIGRATION_MASTER_PLAN.md`（含 §2.1 整改要求、§3 样板/检查表、§1.5 新顺序）。
  4. 写 `docs/CODE_REVIEW_CHECKLIST.md`。
  5. 更新 `H723_PORT_AI_HANDOFF.md`：§1.1/§3.2 状态、§2 整改要求、§5 5.8、§6 顺序。
- **整改清单**：本子计划只新增文档/目录，不改任何源码；无行为风险。
- **证据**：zip 可列出关键文件；清单行数；F407 哈希对比一致（见 §2）。
- **结论**：P0.1 完成。
- **下一步**：P0.2 550 选项位/时钟只读复核（待审批）。

## 2. 校验记录（2026-11-19 15:17）

- **F407 源码清单复算**：SHA256 与 `F407_source_sha256_20261119.csv` **一致**（117 files）；F407 未被修改。
- **550 源码清单复算**：SHA256 与 `H723_550_source_before_P0.1.csv` **一致**（27 files；Core/project/.vscode，排除 build）；P0.1 只新增 docs/BSP/App 目录，未改源码。
- **备份 zip**：`tar -tf` 退出 0；550 关键文件 `Core/Src/main.c`、`project/CMakeLists.txt`、`.ioc` 在包内；F407 关键文件 `mission_waypoints.c`、`servo.c`、`docs/PERIPHERALS.md` 在包内。
- **文档编码**：master plan / checklist / log / handoff 均为 UTF-8 无 BOM、LF；`read` 回读中文正常；无换行丢失。
- **handoff 回读**：§1.1/§2/§3.2/§5/§6/§8/§9/§10 的新增内容在正确位置（grep 行号已记录）。
- **执行说明**：P0.1 是总计划 §10.1 明确授权的第一步（备份/落盘），先执行；P0.2 起按子计划逐个审批。
- **结论**：P0.1 通过；可以进入 P0.2（只读选项位/时钟）——等待硬件连接与批准。

## 3. Gate 0 待确认（来自总计划 §9）

1. 代码内容整改范围/标准；`mission_waypoints.c` 样板。
2. 串口/ZDT 提前顺序；HC05/陀螺是否也提前。
3. 工程基座：原地 / 复制。
4. 调试串口：USART1 PA9/PA10（H4/H8）；HC05 USART6 PG14/PG9（PA13/14 是 SWD）——已确认。
5. 扩展板 V2.0：CN1 默认、CN4 视觉、OLED 做但不使用、结构电机暂不做、8.4V/电源用户处理——已确认。
6. ZDT 电机/驱动器是否可用（P2，CN2/3/6/7）。
7. P0.2 已读：RDP=0xAA、CPU_FREQ_BOOST=0、FLASH_ACR=0x33；未写选项位。
8. HAL 源文件：已放顶层 `project/CMakeLists.txt` 用户区（uart/uart_ex/spi）。
9. ZDT 先基线后整改 vs 直接整改。
10. F407 当前工作区作为参考，不做 git 清理。
11. `sscanf %f` 最小修复权限。
12. “550HZ”= 550 MHz。

## 4. P0.2 550 基线只读记录（2026-11-19）

- **探针**：WCH-Link CMSIS-DAP（VID:PID 1A86:8012，COM10）；OpenOCD 0.12 + `target/stm32h7x.cfg`；`adapter speed 500 kHz`（1800 kHz 下 halt 不稳，500 kHz 下 `reset halt` 正常）。
- **选项位（只读，未写）**：
  - `FLASH_OPTSR_CUR (0x5200201C) = 0x0306AAD0` → RDP = 0xAA（Level 0，无读保护）。
  - `FLASH_OPTSR2_CUR (0x52002070) = 0x00000000` → **CPU_FREQ_BOOST（bit 2）= 0（未使能）**。
  - `FLASH_ACR (0x52002000)`：复位后 0x37；运行后 **0x33** → LATENCY=3（`FLASH_LATENCY_3` 生效）。
  - 复位后 PC = `0x08002204`（用户 Flash 的 Reset_Handler）→ BOOT0=0。
- **时钟（P0.4 运行后 SWD 读）**：`SystemCoreClock = 0x20C85580 = 550,000,000`（CPU/SysTick 时钟）；HCLK=275 MHz（D1CFGR /2）；APB1/2=137.5 MHz；定时器 275 MHz。
- **结论**：RDP/BOOT0/Flash latency 正常；**CPU_FREQ_BOOST=0**。用户此前 550 小灯通过，本次 P0.4 在 boost=0 下也跑到 550（PB2 心跳 500 ms），说明“boost=0 必然 HardFault”的历史结论不成立/至少不是唯一原因（更像 3.3V 电源问题）。**未改任何选项位**；若后续 550 不稳定，再按交接文档 §3.2 使能 boost 或降到 520。
- **备注**：OpenOCD `reset halt` 会停 CPU；读取后已由 P0.4 烧录的 reset 恢复运行。

## 5. P0.3 引脚/供电审计（扩展板 V2.0 修订，2026-11-19）

- **目标**：把引脚表变成可接线的单一源；以扩展板 V2.0 为准。
- **依据**：`D:\硬件资料\ProPrj_STM32H723ZGT6加拓展版V2.0_copy1_2026-11-15.epro2`（2026-11-15，已确认）。从原理图提取连接器网络。
- **扩展板连接器**：
  - CN2/3/6/7 底盘电机 4×XH2.54-4P：12V/GND/PD5/PD6（USART2）
  - CN4 视觉 XH2.54-4P：5V/GND/PB10/PB11（USART3）
  - CN5 陀螺 XH2.54-4P：5V/GND/PE7/PE8（UART7）
  - CN8/9 结构电机 2×XH2.54-4P：12V/GND/PC10/PC11（UART4）
  - CN1 SPI 屏 2×13 IDC：5V/GND/PB7/PB8/PB9/PB12/PB13/PB14/PB15（SPI2）
  - U1/U2/U3 舵机 3×XH2.54-3P：8.4V/GND/PC6、PC8、PC7（TIM3 CH1/CH3/CH2）
  - U4/U5/U6 电源：12V/5V/8.4V
  - H1–H8 GPIO 扩展/对插排针
- **产出**：
  - `BSP/Board/board_pins.h`：调试 USART1 PA9/PA10、HC05 USART6 PG14/PG9、陀螺 UART7 PE7/PE8、视觉 USART3 PB10/PB11（预留）、ZDT USART2 PD5/PD6、结构 UART4 PC10/PC11（暂不做）、SPI2 PB13/14/15 + PB12/8/9/7（默认已确认）、TIM3 PC6/PC8/PC7、OLED PF0/PF1（`BOARD_OLED_ENABLE=0`）、PA0/PB2。
  - `docs/PERIPHERALS.md`：连接器/映射/时钟/DMA/供电/待确认。
- **调试**：SWD PA13/PA14；PA9/PA10 没被扩展板占用，做调试（USART1）；HC05 改 USART6 PG14/PG9（H1/H5）。
- **源码影响**：只改 board_pins.h + 文档；现有源码未改。
- **校验**：board_pins/docs UTF-8 无 BOM；F407 哈希清单一致；550 现有源码（Core/project/.vscode）清单一致；新增文件仅在 BSP/docs。
- **用户确认（2026-11-19）**：
  1. CN1 控制脚用默认（PB12=CS、PB8=DC、PB9=RST、PB7=LED）。
  2. CN4 主要给视觉；调试 USART1 PA9/PA10；HC05 USART6 PG14/PG9。
  3. OLED 做但不使用（`BOARD_OLED_ENABLE=0`）。
  4. 结构电机暂不做。
  5. 舵机 8.4V/电源由用户处理。
- **结论**：P0.3 关闭（引脚/供电按扩展板 V2.0 + 上述确认）。
- **P0.2 状态**：等待探针/板子接入（当前无 ST-LINK/WCH-Link）；接好后只读复核选项位/时钟。

## 6. P0.4 骨架 / 构建 / 烧录（2026-11-19）

- **目标**：main 干净；Board/App/Selftest；HAL UART/SPI/TIM 打开；构建/烧录/PB2 心跳。
- **改动**：
  - 新增 `BSP/Board/board.c/h`（PB2 心跳初始化）、`BSP/Selftest/selftest.c/h`（500 ms 非阻塞翻转）、`App/app.c/h`（App_Init/App_Loop）。
  - `Core/Src/main.c`：MPU/HAL/Clock/MX_GPIO + `Board_Init/App_Init/while(App_Loop)`；删除 PB0/PB1/PB2 三灯测试。
  - `Core/Inc/stm32h7xx_hal_conf.h`：打开 `HAL_UART/SPI/TIM`。
  - `project/CMakeLists.txt`：加入 board/app/selftest + HAL `uart/uart_ex/spi` 源与 include。
- **构建**：`cmake --preset Debug-Local` + `--build --preset Debug-Local --clean-first`；32/32；FLASH 8984 B，DTCM 1592 B；无警告。
- **烧录**：WCH-Link CMSIS-DAP，OpenOCD `adapter speed 1000`；`program ... verify reset exit`；Programming Finished / **Verified OK** / Resetting Target。
- **运行证据**：
  - SWD 读 `SystemCoreClock=0x20C85580`（550 MHz），`uwTick` 递增。
  - `GPIOB ODR (0x58020414)` 采样 `0x00000004 / 0x00000004 / 0x00000000 / 0x00000004`（间隔 300 ms）→ PB2 心跳翻转。
- **结论**：P0.4 通过；下一步 P1.1（USART1 PA9/PA10 调试串口 + 1 ms 时基）。
- **备注**：P0.4 在 `CPU_FREQ_BOOST=0` 下运行；见 P0.2 记录。

## 7. P1.1 调试串口 + 1 ms 时基（2026-11-19）

- **改动**：新增 `Core/Src/usart.c`、`Core/Inc/usart.h`、`BSP/Debug/dbg.c/h`；`Board_Init` 调 `DBG_Init`；`App_Init` 打 BOOT；`Selftest` 每秒打 `tick`；CMake 加 usart/dbg。
- **构建**：34/34；FLASH 18968 B，DTCM 2160 B；无警告。
- **烧录**：WCH-Link 1000 kHz；Programming Finished / **Verified OK** / Resetting Target。
- **固件侧证据**：`USART1_CR1=0x0000800D`（UE/TE/RE）、`BRR=0x00000951`、`GPIOA_AFRH=0x00000770`（PA9/PA10 AF7）、`USART1_ISR=0x006000D0`（TC/TXE）→ USART1 已配置并发送过。
- **串口验收**：COM10 115200 收到 `tick=252000 / 253000 / 254000 / 255000`，每秒 +1000（开头 `000` 是打开瞬间截断的半行）。
- **SWD 复核**：`uwTick (0x2000007C)` `0x0003D40F → 0x0003D54D`（300 ms）；`GPIOB ODR` `0x4 → 0x0`（PB2 心跳）；`USART1_ISR=0x006200FA`。
- **探针**：重新接好后 `cannot read IDR` 消失；WCH-Link CMSIS-DAP + COM10 正常。
- **结论**：P1.1 通过（115200 日志、1 s tick、心跳）；下一步 P0.5（DMA `.dma_buf`/DWT）→ P1.2（先审简化代码）。
- **用户新增规则（A17）**：大段移植先给用户看简化后的函数清单/关键代码/差异，确认“确实简单了”后再写入。

## 8. P0.5 DMA 安全内存 / DWT 微秒（2026-11-19）

- **改动**：`project/STM32H723XG_FLASH.ld` 加 `.dma_buf (NOLOAD)` 到 RAM_D2（0x30000000，32 KB）；新增 `BSP/Board/bsp_delay.c/h`（DWT）；`Board_Init` 调 `BSP_DWT_Init`；`Selftest` 加 `.dma_buf` 测试缓冲 + DWT 1000 µs 打印；CMake 加 `bsp_delay.c`。
- **构建**：35/35；FLASH 19296 B，DTCM 2160 B，**RAM_D2 64 B**；无警告。
- **Map/符号**：`__dma_buf_start=0x30000000`、`__dma_buf_end=0x30000040`、`s_dma_test_buf=0x30000000`。
- **运行**：COM10 收到 `DWT 1000us=550087 cycles (expect 550000)`（+0.016%）；`BOOT H723 550MHz`。`dma_buf=...` 行在复位/打开串口瞬间被截掉，但 map/nm 已确认 0x30000000。
- **D-Cache**：`main.c`/`system_stm32h7xx.c` 无 `SCB_EnableDCache/ICache`；保持关闭。
- **结论**：P0.5 通过；下一步 P1.2（先审简化 `usart.c`）。

## 9. P1.2 USART2 ZDT 物理层（A 方案，2026-11-19）

- **方案**：A（HAL + handle private）。`huart1`/`huart2`/`hdma_usart2_*` 全部 `static` 在 `usart.c`；`usart.h` 只留 `UART1_*`、`DBG_UartSend` 和缓冲区；IRQ handler 放 `usart.c`，`stm32h7xx_it.c` 未改。
- **代码**：`Core/Src/usart.c`/`Core/Inc/usart.h`、`BSP/Debug/dbg.c`（改调 `DBG_UartSend`）、`BSP/Board/board.c`（`MX_USART2_UART_Init` + `UART1_Start_Receive_DMA`）。
- **构建**：35/35；FLASH 40012 B，DTCM 2552 B，RAM_D2 576 B；无警告。
- **烧录**：WCH-Link 1000 kHz；**Verified OK**；COM10 仍收到 `tick=2000/3000`（P1.1 未回归）。
- **USART2/DMA 实测**：
  - `USART2_CR1=0x0000001D`（UE/TE/RE/IDLEIE）、`BRR=0x000004AA`、`GPIOD_AFRL=0x07700000`（PD5/PD6 AF7）。
  - `DMA1_Stream1`（S1 基址 0x40020028）：`CR=0x00120417`（EN=1）、`NDTR=0x100`、`PAR=0x40004424`（USART2 RDR）、`M0AR=0x30000140`（`uart1_rx_buf`）。
  - `DMA1_Stream3`（S3 基址 0x40020058）：`CR=0x00110440`（EN=0，TX 未启动）；`uart1_tx_buf=0x30000040`。
  - `uart1_rx_flag=0`、`uart1_rx_len=0`（PD6 无信号）；RX DMA 已挂好。
- **结构体**：0 个自定义 struct/enum；只有 HAL 必需的 2 个 UART handle + 2 个 DMA handle，全部 static；`nm` 显示 `huart1/2` 为局部 `b`。
- **结论**：P1.2 物理层代码/构建/烧录/寄存器通过；TX/回环/IDLE 数据待 USB-TTL 或 PD5↔PD6 跳线验证；下一步 P1.3/P1.4/P2（P2 ZDT 大段先审）。

## 10. P1.3/P1.4 UART7 陀螺 + USART6 HC05 物理层（2026-11-19）

- **代码**：`usart.c/h` 增加 UART7 单字节 IT、USART6 DMA1 S5/S6（RX circular / TX normal）、`HC05_DMA_RX_BUF`/`hc05_tx_buf`、`HC05_UartSend`/`HC05_UartStart`；`board.c` 初始化并挂接收。`huart7`/`huart6` 仍 static，头文件不露 handle。
- **不做**：GyroUART/HC05 的帧解析没有搬；P9/P8 再做，避免大段搬运。
- **构建**：35/35；FLASH 44804 B，DTCM 3096 B，RAM_D2 992 B；无警告。
- **烧录**：WCH-Link 1000 kHz；**Verified OK**；COM10 仍收到 `tick=2000/3000`。
- **UART7 实测**：`CR1=0x0000002D`（UE/TE/RE/RXNEIE）、`BRR=0x000004AA`、`GPIOE_AFRL=0x70000000`/`AFRH=0x00000007`（PE7/PE8 AF7）。
- **USART6 实测**：`CR1=0x0000000D`（UE/TE/RE）、`BRR=0x000004AA`、`GPIOG_AFRH=0x07000070`（PG9/PG14 AF7）。
- **DMA1 S5（USART6 RX）**：`CR=0x0012051F`（EN + CIRC）、`NDTR=0x100`、`PAR=0x40011424`、`M0AR=0x30000040`（`HC05_DMA_RX_BUF`）；S6 TX `CR=0x00110440`（EN=0）。
- **缓冲**：`HC05_DMA_RX_BUF=0x30000040`、`hc05_tx_buf=0x30000140`、`uart1_tx_buf=0x300001e0`、`uart1_rx_buf=0x300002e0`；RAM_D2 992 B。
- **状态**：`uart7_rx_flag=0`、`HC05_DMA_TX_PENDING=0`（无信号）；物理层就绪，数据/回环待接模块或跳线。
- **结论**：P1.3/P1.4 物理层完成；Gyro/HC05 协议留 P9/P8；下一步 P2 ZDT（大段先审）或 P3 TIM6。

## 11. P2 ZDT 协议（B 全 API，简化协议；2026-11-19）

- **代码**：`App/ZDT/zdt_protocol.c` 用“单字节环 + 功能码固定回包长度 + 单 pending”简化实现；`zdt_cmd.c/h` 保留 F407 全量 API（B）；`zdt_angle_poll.c` 简化为 4 地址表；`zdt_bus_test.c` 改用 DBG 串口、地址 1；`usart.c` 的 USART2 IDLE 回调接 `zdt_uart_on_bytes()`；`app.c` 加 `zdt_poll_rx()` 和 `ZDT_BusTest_Run()`。
- **构建**：39/39；FLASH 49504 B，DTCM 3464 B，RAM_D2 992 B；无警告。
- **烧录/测试（2026-11-19）**：500 kHz 烧录 **Verified OK**（1000 kHz 会掉 SWD）。启动 `A1 PING` 返回 `st=3`（TIMEOUT）、`last=00`、`rx_flag=0`、`rx_len=0`、`ok=0`、`nack=0`。
- **寄存器复核**：`USART2_CR1=0x1D`、`CR3=0x41`（DMAR+EIE，DMAT 在 DMA 完成后被 HAL 清掉）、`ISR=0x006000C0`（TC/TXE）；`DMA1_Stream3`（TX）`CR=0x00110446`（EN=0）、`NDTR=0`、`PAR=0x40004428`（TDR）、`M0AR=0x300001E0`（`uart1_tx_buf`）；`DMA1_Stream1`（RX）`CR=0x00120417`（EN=1）、`NDTR=0x100`；`uart1_tx_buf` 最后为 `01 FE 98 00`（Stop 帧）。**TX DMA 已完成，RX 无字节**。
- **判断**：不是 USART2 TX 固件/校验/地址/长度解析问题；剩下电机 12V/GND、CN2 的 PD5/PD6 与电机 RX/TX 交叉、地址 1/115200/0x6B、PD6 回线。
- **待验证**：PD5↔PD6 自环（别碰 12V），期望 `rx_flag=1`、`rx_len=3`；若仍 0/0，再查 RX 引脚/IDLE/DMA。
- **USART2 TX/RX 复核（2026-11-19）**：USART2 PD5/PD6 接到 WCH-Link UART 后，COM10 读到 `01 1F 6B 01 FE 98 00 6B`（A1 PING + Stop），**TX 确认**。PC 模拟 ZDT Stop 应答 `01 FE 02 6B`，固件 `uart1_rx_buf=01 FE 02 6B`、`rx_flag=1`、`rx_len=4`、`s_last_ack=0x02`，S1 已重新挂好，**RX 与 4 字节状态应答解析确认**。PING 的 7 字节版本应答 `01 1F 00 01 00 01 6B` 未赶在 200 ms 内（或已被 Stop 覆盖），A1 PING 仍失败走 Stop；这是 PC 模拟时序，不是 MCU TX/RX。
- **下一步**：电机接回 CN2/3/6/7，查 12V/GND、地址 1、115200、0x6B、PD5/PD6 交叉，复位复测 A1；P2.2/P2.3 随后。

## 12. P3 TIM6 50 ms 时基（2026-11-19）

- **代码**：新增 `App/CtrlTick/ctrl_tick.c/h`；TIM6 `PSC=27499`、`ARR=499`（275 MHz → 10 kHz → 50 ms）；`Board_Init()` 调 `CtrlTick_Init()`；`App_Loop()` 每 50 ms 打印 `t6 dt=`。
- **CMake**：加 `App/CtrlTick/ctrl_tick.c` 和 include；HAL TIM 已在 `STM32_Drivers` 目标里，**没有再重复加**（重复加会 `multiple definition`）。
- **构建**：通过；FLASH 46152 B，DTCM 3440 B，RAM_D2 992 B；无警告。
- **烧录/测试**：500 kHz 烧录 Verified OK。TIM6：`CR1=1`（CEN）、`DIER=1`（UIE）、`PSC=27499`、`ARR=499`、`CNT=460`，50 ms 定时器在跑；COM10 当前不在 USART1，`t6 dt=` 文字待接 PA9 看。
- **下一步**：P4 伺服（TIM3 50 Hz、PC6/PC8/PC7、1–2 ms）；ZDT V2.0.6 等厂家。

## 13. 子计划记录模板

```text
### Px.y 标题（日期）
- 目标：
- 改动文件：
- 整改清单（内容级/思路级）：
- 删除/保留：
- 构建/烧录：
- 行为证据（测试项—期望—实测）：
- 风险/未做：
- 结论：
- 下一步：
```

## 14. 后续记录

（按子计划追加。）

## 15. P11.0 地图/路径代码预落盘（2026-11-20，待硬件自检）

- **背景**：用户暂时不能提供单片机调试（P4 伺服暂停，板子/探针不在）；先落不依赖实物的地图/路径层。
- **新增文件（14 个）**：
  - `App/Mission/mission_waypoints.h/.c`：`MISSION_WP[]` 站点表、环号 Y 偏、`Mission_ResolveGoto`。
  - `App/Mecanum/mecanum.h/.c`：麦轮正逆解（`nav.h` 的 `mec_t` 依赖；纯数学）。
  - `App/Nav/nav_types.h`、`nav_cfg.h`、`nav_global.h/.c`：可见性图 + Dijkstra + `Vref`/`Project`。
  - `App/Nav/nav.h/.c`、`nav_slip.h/.c`：跟踪运行时 + 摩擦圆限加速度。
  - `App/Nav/nav_selftest.h/.c`：离线自检（`NAV_SELFTEST` 默认 **0**）。
- **改动现有文件**：`App/app.c`（`#if NAV_SELFTEST` 调 `Nav_Selftest_Run`）、`project/CMakeLists.txt`（+8 源文件、+3 include）。
- **内容级整改（不改行为/算法/宏值）**：
  - waypoints：环偏 if/else → `s_ring_dy_m[3]` 表；环号非法限幅收到 `place_with_ring` 一处；删无用的 `mission_taskcode.h` 依赖。
  - mecanum：`Mec_ScaleWheelVel` 8 分支 → `fabsf/fmaxf`；零半径/L 判断改 `fabsf`。
  - nav_global：`INF→NAV_INF`；删 `fmax2/fmin2` 改用 `fmaxf/fminf`；`Vref` 三段循环 → `nav_seg_at` 两段（删不可达第三循环）；`Plan` 抽 `collect_rects`/`fill_path`（Dijkstra 原样）；`Project` 删未用的 `best_i`。
  - nav：4 处清速度 → `nav_clear_speed()`；`0.05f/0.15f` → `NAV_MIN_VREF_MPS`/`NAV_CREEP_MPS`（数值不变）。
  - nav_slip：`s_a_lim` → `s_a_cap_mps2`（单位进名字）。
- **构建证据（ARM clang，未烧录）**：
  - 默认（`NAV_SELFTEST=0`）：46/46，exit 0，**0 诊断**；FLASH **46152 B**、DTCM 3440 B、RAM_D2 992 B —— 与 P3 相同，因无调用者被 `--gc-sections` 丢弃。
  - 自检构建（临时 `NAV_SELFTEST=1`，已改回 0）：+3 目标重编；FLASH **59672 B**（+13,520 B）、DTCM **4336 B**（+896 B = nav `s_path` 776 B + `s_temp` 96 B + 对齐）；`nm` 可见 `Mission_ResolveGoto`/`NavGlobal_Plan`/`Nav_SpinOnce`/`NavSlip_Filter`/`Nav_Selftest_Run` → **链接通过**。
  - 复原（0）：FLASH 回 46152 B，0 诊断。
- **未做/风险**：未烧录，`[navt]` 的 PASS/FAIL 尚无实测；跟踪轨迹校验留 5 cm 切角容差（自检注释已说明）；`mission.c`/`mission_motion.c`/`actuator.*` 未移植，未接 `App_Loop`；四轮 ZDT 地址暂沿用 F407 1–4（待 P2）。
- **下一步**：有板子时 `NAV_SELFTEST=1` 烧一次，看 COM10 `[navt]`；通过后 P11.1（Mission 状态机）与 P10（Actuator/Mecanum 下发）。

## 16. P11.1 Mission 状态机落盘（2026-11-20，构建通过；未烧录）

- **目标**：把 F407 整场任务状态机接到 H723 `App_Loop`，用固定输入验证状态迁移/超时/任务码；不依赖硬件。
- **新增文件（10 个）**：
  - `App/Mission/mission.h/.c`：状态机（IDLE→GOTO_QR→…→DONE/FAULT）。
  - `App/Mission/mission_cfg.h`：时限/阈值/几何；H723 增加两个开关（见下）。
  - `App/Mission/mission_motion.h/.c`：超时三函数 + GOTO/NUDGE/HOLD + 里程计。
  - `App/Mission/mission_taskcode.h/.c`：任务码解析（显示部分受宏控制）。
  - `App/Mission/mission_selftest.h/.c`：整场固定输入自检（默认 0）。
  - `App/Actuator/actuator.h/.c`：轮系/夹爪接口（P10 依赖；总线默认关）。
  - `BSP/Gyro/GyroUART.h/.c`：陀螺占位（`GyroUART_GetYaw()` 恒 0，P9 补真实 UART7 帧）。
- **改动现有**：`App/app.c`（`Mission_Init` + `Mission_CommPoll/Step` + 两个自检挂钩；删除 `t6 dt=` 打印）、`App/Nav/nav_cfg.h`（`ACTUATOR_ZDT_VEL` 默认 1→0）、`project/CMakeLists.txt`（+6 源、+2 include）。
- **内容级整改（状态语义/超时优先级不变）**：
  - 超时判断 4 个 if → `s_timeout_fault[]` 表（数组顺序即优先级 GOTO→ALIGN→ARM→NO_MOVE）。
  - `show_state` 14 分支 switch → `s_state_name[]` 表 + 下标（仅 `MISSION_USE_DISPLAY=1` 编译）。
  - 三段 ALIGN 重复逻辑 → `align_step(next_state)`；删死变量 `s_arm_is_place`。
  - OLED/LCD 调用统一收进 `MISSION_USE_DISPLAY`，默认 0 不编译。
- **H723 平台适配（非任务参数）**：
  - `MISSION_FAKE_IO` 1→0：PA0 EXTI（P5）/视觉/P8 未就绪前不自动启动；自检自己注入。
  - `MISSION_USE_DISPLAY` 0：OLED（P6）/LCD（P7）未移植。
  - `ACTUATOR_ZDT_VEL` 1→0：USART2 未初始化（P2 暂停），速度只做逆解、不上总线。
  - 陀螺 `GyroUART_GetYaw()` 占位 0；`Mission_OdomReset` 以 0 为零偏。
- **App 集成**：`App_Init` → `Mission_Init()`；`App_Loop` → `Mission_CommPoll(); Mission_Step();`。CtrlTick 50 ms 改由 `Mission_MotionPoll` 内的 Nav 消费，删除 `t6 dt=` 打印（Selftest 的 `tick=` 1 s 打印保留）。
- **构建证据（ARM clang，未烧录）**：
  - 默认（`MISSION_SELFTEST=0`）：52/52，exit 0，**0 诊断**；FLASH **63408 B**、DTCM **4664 B**、RAM_D2 992 B；`nm` 有 `Mission_Step`/`Mission_CommPoll`/`Mission_MotionPoll`/`Actuator_Poll`/`GyroUART_GetYaw`。
  - 自检构建（临时 `MISSION_SELFTEST=1`，已改回 0）：FLASH **64176 B**（+768 B），0 诊断；`Mission_Selftest_Run` 链接。
- **未做/风险**：未烧录，`[mst]` 状态迁移与虚拟整场（约 20–35 s）无实测；陀螺/视觉/按键/OLED/LCD/P10 总线均为占位或关闭；Nav 开环积分决定到位，真机里程计漂移未处理；轮速不下发（ZDT_VEL=0）。
- **下一步**：有板子时 `MISSION_SELFTEST=1` 烧一次看 `[mst]`；通过后接 P5（PA0 EXTI）、P9（UART7 陀螺帧）、P10（ZDT 四轮），再定 P4 伺服。

## 17. P4/P5/F3-Pose 预留代码（2026-11-20，已写不调用；构建通过）

- **范围（用户 2026-11-20）**：OLED/LCD/HC05 **不移植**（仅保留 `BSP/OLED`、`BSP/LCD`、`BSP/HC05` 空目录）；P4 伺服、P5 PA0 EXTI、F3-Pose 姿态接收 **先写代码、暂不调用**。
- **新增文件**：
  - `BSP/Servo/servo.h/.c`：TIM3 PC6/PC8/PC7（CH1/CH3/CH2，AF2），`PSC=274`/`ARR=19999`（1 µs），CCR 500–2500；API/限幅/回中位与 F407 一致；`Board_Init` 未调用。
  - `BSP/Pose/pose_link.h/.c`：解析 F3-Pose 的 `AA 55 | LEN | CRC8 | DATA(17B) | CRC16` 帧（CRC8/SMBUS + CRC16/CCITT-FALSE）；x/y 0.001 mm、yaw 0.01°；`PoseLink_GetWorld()` 做局部系→场地系平移+旋转；不打开 UART，未调用。
  - `BSP/Board/board.c/h`：`Board_StartBtnInit(cb)`（PA0 上拉/下降沿 EXTI0、回调注册）、`HAL_GPIO_EXTI_Callback`、`EXTI0_IRQHandler`；`Board_Init` 未调用。
- **改动**：`project/CMakeLists.txt`（+2 源、+2 include）。
- **构建证据（未烧录）**：52/52，exit 0，**0 诊断**；FLASH **63408 → 63536 B**（+128 B，只有 EXTI0 向量拉入的回调；servo/pose 无调用者被 gc-sections 丢弃）、DTCM 4664→4672 B。
- **F3-Pose 协议（只读参考）**：`Algo/pose_protocol.c`、`BSP/bsp_pose_uart`、`Mod/mod_pose_link.c`；F3 侧 U1=PA9/PA10、460800/8N1、200 Hz 上报（每 5 ms），基础帧 24 B，可选 ENC1/ENC2 TLV（默认不发）。
- **未做/待定**：姿态链路接主控哪个 UART 未定（USART3 PB10/PB11 或 UART7 PE7/PE8）；未写 460800 UART 初始化/接收钩子；`mission_motion` 仍用 `GyroUART` 占位 + Nav 开环积分，等接线后改成 `PoseLink`。
- **下一步**：用户逐步测试；建议顺序 P5 → Pose 链路 → P4。

## 18. F3-Pose 姿态链路接 UART7（CN5，2026-11-20；构建通过；未烧录）

- **决定（用户 2026-11-20）**：姿态走“标注陀螺仪”的 **CN5 = UART7（PE7=RX / PE8=TX）**；不再移植 GyroUART 协议。
- **改动**：
  - `Core/Src/usart.c`：UART7 波特率 115200→**460800**（F3-Pose 8N1）；`HAL_UART_RxCpltCallback` 的 UART7 分支把字节喂 `PoseLink_OnByte()`（`uart7_rx_flag` 保留）。
  - `BSP/Board/board.c`：`Board_Init` 里 `MX_UART7_UART_Init(); PoseLink_Init(); UART7_Start_Receive_IT();`。
  - `BSP/Pose/pose_link.h`：新增 `POSE_LINK_DEBUG`（默认 0）；=1 时 `App_Loop` 每秒打印 `[pose] x=..mm y=..mm yaw=.. ok/bad`。
  - `App/app.c`：`#if POSE_LINK_DEBUG` 打印块（默认不编译）。
  - `BSP/Board/board_pins.h`：CN5 注释改为“姿态链路 460800”。
- **构建证据（ARM clang，未烧录）**：
  - 默认：52/52，exit 0，**0 诊断**；FLASH **64864 B**（63536 → +1328 B，PoseLink 经 ISR 引入）、DTCM **4976 B**（+304 B：解析缓冲 240 + 最近帧/序号等）。
  - `POSE_LINK_DEBUG=1` 临时构建：0 诊断，FLASH 65752 B（+888 B）；已改回 0。
  - ELF 可见 `PoseLink_Init`/`PoseLink_OnByte`，`UART7_IRQHandler` 正常。
  - 解析器用奇偶序号做无锁快照，避免 ISR 写 `s_latest` 与主循环读撕裂。
- **协议（F3 侧只读参考）**：U1=460800/8N1、200 Hz（5 ms）、基础帧 24 B：
  `AA 55 | LEN=17 u16 | CRC8(SMBUS, 前 4B) | 01 | 采样时间 u32 | flags u16 | x i32(0.001mm) | y i32 | yaw u16(0.01°) | CRC16(CCITT-FALSE, DATA)`，全部小端；可选 ENC1/ENC2 TLV（F3 默认不发，解析器忽略）。
- **未做/风险**：
  - 未烧录；没有 F3 实物/接线，`[pose]` 未实测。
  - 单字节 IT 在 460800 下平均每 208 µs 一次（200 Hz×24 B）；实测若丢字节改 DMA 循环 + IDLE。
  - `Mission_OdomReset`/`Mission_MotionPoll` 仍用 `GyroUART_GetYaw()` 占位 0 + Nav 开环积分，未切到 `PoseLink`（建议加 `MISSION_USE_EXT_POSE` 宏默认 0，逐步打开）。
  - F3 位姿是“固定局部系”，场地系对齐要 `PoseLink_SetOrigin()`；原点/朝向约定待实测。
- **下一步**：接 F3 后 `POSE_LINK_DEBUG=1` 烧一次看 `[pose]`；稳定后再把 `mission_motion` 的 odom 换成 `PoseLink`。

## 19. 视觉串口 + 抓放 + 外部姿态接入（2026-11-20；构建通过；未烧录）

- **用户决定（2026-11-20）**：任务码与视觉偏差都从视觉串口来；抓放函数写在舵机代码里；姿态接进 Mission 前删掉无用的 Gyro 占位；轮速先不着急；调试看 USART1。
- **视觉串口（CN4 / USART3，PB10=TX / PB11=RX，115200）**：
  - 新增 `BSP/Vision/vision_link.{h,c}`：`<>` 定界帧；`<T任务码>` → `Mission_SetTaskString`；`<Vdx_mm,dy_mm,dyaw_mrad>` → `Mission_SetVision`（内部换算 m/rad）。ISR 只组帧，主循环 `VisionLink_Poll()` 分发；未注册回调时丢弃。
  - `Core/Src/usart.c`：USART3 115200 8N1、PB10/PB11 AF7、单字节 IT、`USART3_IRQHandler`、错误恢复。
  - `BSP/Board/board.c`：`MX_USART3_UART_Init(); VisionLink_Init(); USART3_Start_Receive_IT();`
  - `App/app.c`：注册 `Mission_SetTaskString`/`Mission_SetVision` 回调；`App_Loop` 里 `VisionLink_Poll()`；`VISION_DEBUG=1` 时打印 `[vis]`（默认 0）。
- **抓放**：`BSP/Servo` 增加 `Servo_Grab(grab)`；`SERVO_GRIP_CH`/`SERVO_GRIP_OPEN_DEG`/`SERVO_GRIP_CLOSE_DEG` 宏（默认 SERVO_1、0°/90°），仍不调用，等实机调角度后由 Actuator 接。
- **删除无用姿态（GyroUART）**：
  - 删除 `BSP/Gyro/GyroUART.{c,h}`；CMake 去掉源文件与包含路径。
  - `mission_motion.c`：`odom_refresh_yaw()`（陀螺占位）→ `odom_refresh_pose()`（`PoseLink_GetWorld`；超过 `MISSION_POSE_MAX_AGE_MS` 视为无姿态）；`Mission_OdomReset()` 用 `PoseLink_GetLocal()` + `PoseLink_SetOrigin()` 把 F3 当前位姿映射到 `WP_HOME`；Nav 分支有姿态时丢弃开环积分，无姿态时保留（自检仍可跑）。
  - `mission_cfg.h`：+`MISSION_POSE_MAX_AGE_MS=100`、`MISSION_DEBUG=1`。
  - `mission.c`：状态变化打 USART1 `[ms] state=… fault=…`（OLED 不做后靠它看流程）。
- **构建证据（ARM clang，未烧录）**：
  - 默认：54/54，exit 0，**0 诊断**；FLASH **68120 B**、DTCM **5272 B**、RAM_D2 992 B。
  - 临时 `VISION_DEBUG=1` + `MISSION_SELFTEST=1`：0 诊断，FLASH 68928 B；已改回 0。
  - ELF：`VisionLink_Init/OnByte/Poll`、`USART3_IRQHandler`、`PoseLink_GetLocal` 在；`Servo_Grab/Servo_Init` 不在（未调用）。
- **未做/风险**：
  - 未烧录；视觉、姿态、抓放都没有实测。
  - 视觉协议是新定的（`<T…>` / `<V…>`），视觉端要按此发；若已有格式，只改 `vision_dispatch()` 一处。
  - 视觉串口 115200 为暂定；模块若用别的波特率改 `VISION_BAUD`（`vision_link.h`）。
  - 抓放只动 `SERVO_1`，角度/方向按实车调；Actuator 尚未调用 `Servo_Grab`。
  - 外部姿态原点/朝向按“上电时车在 HOME、yaw 与场地一致”的假设；不符时改 `Mission_OdomReset()` 的映射。
  - 轮速仍未下发（`ACTUATOR_ZDT_VEL=0`）。
- **下一步**：烧录看 `[ms]` / `[vis]` / `[pose]`；接实机后调抓放角度；按需打开 `MISSION_FAKE_IO`。

## 20. 路径规划离线测试（2026-11-20；镜像 20000 起点 PASS）

- **目的**：把路径/地图部分单独取出来，随机起点 → 二维码 `WP_QR`，验证能规划、不穿禁区。
- **方法**（本机无主机 C 编译器，只有 ARM clang）：
  - `tests/nav/nav_host_test.c`：真代码主机测试（`nav_global.c` + `mission_waypoints.c`），含独立采样校验；ARM 侧只做语法编译（`-c` 通过，3456 B 目标文件），有主机 gcc/clang 时可直接跑。
  - `tests/nav/nav_mirror_test.py`：`numpy.float32` 逐行镜像同一算法，用于本机实际跑结果；另含边界外 1 cm 压力点与临时圆障用例。
- **结果（镜像，20000 随机起点，场地 0..2.4 m，目标 WP_QR）**：
  - 自由起点 12130：规划成功 12130、失败 0、终点错 0、穿禁区 0；
  - 禁区起点 7870：全部正确拒绝，误规划 0；
  - 边界外 1 cm 压力点 16：全部通过；
  - 临时障（QR 前 r=80 mm）：107 条绕行成功，0 失败；
  - 最小离禁区距离 0.0 mm（贴膨胀边界，符合可见性图设计）。
  - 典型路径：`(0.30,0.30)→(1.15,0.40)→(1.25,1.15)→(2.10,1.20)` 2.46 m；`(2.20,0.55)→(2.10,1.20)` 0.66 m。
- **结论**：规划层随机起点均可达二维码区且折线不进禁区；起点在禁区内的错误输入会拒绝。
- **局限**：镜像是 float32 重实现，不是编译后的 ELF；`nav_host_test.c` 仅做了 ARM 语法编译，未在主机运行；实车仍需 `NAV_SELFTEST` 上板验证。
- **下一步**：有主机编译器时跑 `nav_host_test 20000` 做交叉验证；实车按需调 `NAV_ROBOT_R_M`（定位误差大就加大）。

## 22. 电机联调入口 ZDT_BUS_TEST（2026-11-20；构建通过；未烧录）

- **需求**：转到电机；先做单电机总线测试，默认不影响生产固件。
- **改动**：
  - `App/ZDT/zdt_bus_test.h`：新增 `ZDT_BUS_TEST`（默认 0）；注释改为 USART2 / 地址 2。
  - `BSP/Board/board.c`：只有 `ZDT_BUS_TEST=1` 时才 `MX_USART2_UART_Init(); UART1_Start_Receive_DMA();`；否则 USART2 保持关闭、PD5/PD6 高阻。
  - `App/app.c`：`ZDT_BUS_TEST=1` 时在 `App_Init` 末尾调 `ZDT_BusTest_Run()`。
- **测试流程（地址 2，USART2 PD5=TX / PD6=RX，115200）**：
  1. 电机 12V、与板子共地；PD5→电机 RX，PD6←电机 TX（交叉）；
  2. `zdt_bus_test.h` 的 `ZDT_BUS_TEST` 改 1，build；
  3. 烧录后看 COM10（USART1）：`A2 PING OK` → `A2 EN OK` → `A2 VEL OK` → `A2 MOTOR OK`；
     失败会打 `st/last/rx_flag/rx_len/ok/nack` 并自动 Stop；
  4. 测完把宏改回 0。
- **构建证据**：
  - 默认（0）：0 诊断，FLASH **68120 B**、DTCM 5272 B；
  - 临时 =1：0 诊断，FLASH **71480 B**（+3.36 KB）、DTCM 5280 B；ELF 有 `ZDT_BusTest_Run`/`MX_USART2_UART_Init`/`USART2_IRQHandler`/`DMA1_Stream1_IRQHandler`；已改回 0。
- **风险**：`=1` 会真的驱动电机（使能 + 60 RPM × 2 s），务必架空/固定；PD5/PD6 离开高阻，不能再接调试器 UART 直连。
- **下一步**：单机通过后做四轮（地址待确认）→ `ACTUATOR_ZDT_VEL=1` → `Actuator_WheelVel` 落总线。

## 23. ZDT 4 地址探测（2026-11-20；构建通过；未烧录）

- **背景**：底盘 4 个电机当前都是 **V1.0.3**（0x1F 应答 7 字节），机械臂以后是 **V2**（8 字节）。用户要求保留 V1/V2 兼容代码，先确认 4 个地址是否都能应答。
- **兼容性**：`ZDT_ReadVersion()` 原有 7 字节（V1.03，`[4..5]` 打包 HW）与 ≥8 字节（V2.0.x）分支**未改动**。
- **改动**：
  - `App/ZDT/zdt_bus_test.c/h`：新增 `ZDT_BusScan_Run()`——地址 1..4 依次发 0x1F 读版本，打印
    `A n OK fw=<maj>.<min>.<patch> hw=<series>/<type>/<ver> rx_len=<7|8>`；失败打 `st/last/rx_len`。
  - `ZDT_BUS_TEST`（默认 0）：=1 时初始化 USART2 并跑 4 地址扫描（只读，不使能/不转）。
  - 新增 `ZDT_BUS_MOVE_TEST`（默认 0）：=1 时在扫描后跑原单电机动作测试（地址 2，60 RPM×2 s）。
  - `App/app.c`：按两个宏调用；`Board_Init` 的 USART2 初始化仍由 `ZDT_BUS_TEST` 控制。
- **期望输出（底盘 V1.0.3）**：
  ```text
  ZDT scan A1..A4 (0x1F)
  A1 OK fw=1.0.3 hw=... rx_len=7
  A2 OK fw=1.0.3 hw=... rx_len=7
  A3 OK fw=1.0.3 hw=... rx_len=7
  A4 OK fw=1.0.3 hw=... rx_len=7
  ZDT scan done
  ```
  机械臂 V2 以后应显示 `fw=2.x.x`、`rx_len=8`。
- **构建证据**：
  - 默认（两宏 0）：0 诊断，FLASH **68120 B**、DTCM 5272 B；
  - `ZDT_BUS_TEST=1`：0 诊断，FLASH **70832 B**（+2.7 KB），`ZDT_BusScan_Run` 已链接，动作测试未链接；
  - 再加 `ZDT_BUS_MOVE_TEST=1`：FLASH 71856 B，`ZDT_BusTest_Run` 已链接；
  - 已改回两个宏 0。
- **风险**：扫描只读；`ZDT_BUS_MOVE_TEST=1` 会真的使能并转 60 RPM；USART2 打开后 PD5/PD6 离开高阻，不能再接调试器 UART。
- **下一步**：4 地址都 OK 后接四轮速度下发（`ACTUATOR_ZDT_VEL=1` + `Actuator_WheelVel`），地址映射待确认。

## 24. 4 地址扫描实测（2026-11-20，硬件已接）

- **烧录**：WCH-Link 500 kHz，`program … verify reset exit`，**Verified OK**。
- **扫描实现补充**：`ZDT_BusScan_Run()` 开机等 1 s、扫 1..4 两轮；结果同时存
  `g_zdt_scan[4]`（每项 status/fw/hw/rx_len）与 `g_zdt_scan_done`，无串口时可用 SWD 读。
- **实测结果（SWD 读 `0x20000884`）**：
  - A1/A2/A3：status=3（`ZDT_ERR_TIMEOUT`）——用户说明当时只接了地址 4，其余 1–3 没接；
  - A4：status=0，**fw=103 → V1.0.3**，hw=2/3/0x0A，**rx_len=7**。
- **串口问题**：
  - COM10 连续 25 s 无任何字节（固件仍在每秒打 `tick=`）；
  - PC 向 COM10 发 `12345678` 后，USART1_ISR `0x4001101C` 无 RXNE、USART2 RX DMA `NDTR`（`0x4002002C`）不变
    → 串口线没有接到 MCU 的 PA9/PA10/PD6，或 COM10 不是该适配器。
  - SWD 侧正常：`uwTick` 递增、USART1_CR1=0x800D、GPIOA_AFRH=0x770、USART2_CR1=0x1D。
- **结论**：4 地址扫描逻辑与 V1.0.3 兼容解析正常（A4 实测 7 字节）；A1–A3 待接线后复位重测。
- **现状**：源码 `ZDT_BUS_TEST=1`（测试态），测完改回 0；串口线待检查。

## 25. 十组多机速度帧 + A4 读回实测（2026-11-20）

- **目的**：验证“多机广播速度帧（A1–A4）”的组帧与速度映射，并用实机 A4 的 0x35 读回证明它读懂了帧。
- **方法**：`ZDT_SPEED_TEST=1` + `ACTUATOR_ZDT_VEL=1`；每例 `Actuator_WheelVel(vx,vy,ω)` → `Actuator_Poll()` 真发使能/速度帧；
  在 `multi_send_only` 抓实际发出的帧；A4 用 `ZDT_ReadSpeed()`（0x35）读回（最多等 2.5 s 进入容差）；
  结果存 `g_zdt_speed_case[10]`，串口不通时用 SWD 读。
- **结果（10/10 PASS，帧全部 37 B，A1–A4 校验通过）**：
  | 例 | (vx,vy,ω) | A4 指令 | A4 读回 |
  |---|---|---|---|
  | 0 | (0.5,0,0) | +95 | +77 |
  | 1 | (-0.5,0,0) | −95 | −77 |
  | 2 | (0,0.3,0) | −57 | −66 |
  | 3 | (0,-0.3,0) | +57 | +48 |
  | 4 | (0,0,0.5) | +29 | +37 |
  | 5 | (0,0,-0.5) | −29 | −22 |
  | 6 | (0.3,0.3,0) | 0 | −7 |
  | 7 | (0.8,0,0) | +153 | +123 |
  | 8 | (1.2,0,0) 超限 | +191 | +157 |
  | 9 | (0,0,0) | 0 | +8 |
- **结论**：
  - 37 B 速度帧结构正确：`00 AA 00 25` + A1..A4 子包（addr/F6/dir/rpm/accel=10/sync/0/6B）+ 尾 `6B`；
  - 29 B 使能帧（首例）A1..A4 子包（F3 AB 01 00 6B）也正确；
  - A4 对自己子包的指令有响应、方向符号正确；幅值在 ±20% 容差内，但普遍低于指令（EMM accel=10 爬升较慢，读回时未到稳态）。
  - 若要看稳态精度：把等待改成固定 2–3 s 后再读、或缩小容差重测。
- **安全/收尾**：测试会真动 A4（最高 191 rpm）；已把 `ZDT_SPEED_TEST`、`ACTUATOR_ZDT_VEL` 改回 0，重新烧生产固件（FLASH 68120 B，Verified OK）。
- **下一步**：串口修好后直接看 `[spd]` 打印；接 A1–A3 后可同样覆盖四台。

## 26. 多机速度帧 + A4 调速时间（从静止起步，2026-11-20）

- **目的**：确认多机命令下串口帧信息（A1–A4）正确，并精确量 A4 的调速时间。
- **方法**：`ZDT_SPEED_TEST=1` + `ACTUATOR_ZDT_VEL=1`；每档先发 0 速、等 `|v|≤5 rpm` 连续 3 次，
  再发目标档；帧 DMA 发完为 t0，延时 20 ms 后每 **5 ms** 读一次 0x35；
  统计 first（方向正确且 |v|≥5）、t90、t95、±5% 连续 3 次、稳态误差。串口看 `[rest]`。
- **结果（fr=1，37 B 帧 A1–A4 全部正确）**：
  | 目标 | first | t90 | t95 | ±5% | 稳态 |
  |---|---|---:|---:|---:|---:|---:|
  | +95 rpm | 106 ms | 1107 ms | 1177 ms | **1191 ms** | +93（−2.1%） |
  | +29 rpm | 71 ms | 337 ms | — | **351 ms** | +27（−6.8%） |
  | −57 rpm | 463 ms | 1044 ms | 1086 ms | **1100 ms** | −56（+1.7%） |
  | +191 rpm | 127 ms | 2220 ms | 2353 ms | **2367 ms** | +184（−3.6%） |
  | −95 rpm | 127 ms | 1128 ms | 1198 ms | **1212 ms** | −92（+3.1%） |
- **结论**：
  - 37 B 速度帧 A1–A4 子包全部正确（此前 10/10 多机用例 + 本轮 5/5 静止起步用例）；
  - 加速/减速近似恒加速度 **≈80 rpm/s**（EMM `accel=10`），`t ≈ rpm/80 + 死区`：
    29 rpm≈0.35 s、95 rpm≈1.2 s、191 rpm≈2.4 s；
  - 反向起步死区比正向大且不稳定（−57 例 463 ms，−95 例 127 ms）；
  - 稳态误差 −2%～−7%（191→184、95→93、29→27），指令越高略偏低。
- **收尾**：`ZDT_SPEED_TEST`、`ACTUATOR_ZDT_VEL` 已改回 0；生产固件 FLASH 68120 B，Verified OK。
- **备注**：要更快调速可调大 `NAV_VEL_ACCEL_EMM`（当前 10）；要更小稳态误差可后续做速度闭环修正。

## 27. accel=200 调速复测（2026-11-20）

- **目的**：对比 EMM `accel=10` 与 `200` 的调速时间/稳态误差。
- **方法**：同 §26（从静止起步，5 ms 读 0x35，±5% 连续 3 次），只改 `NAV_VEL_ACCEL_EMM`。
- **结果（fr=1，帧仍全部正确）**：
  | 目标 | accel=10（±5%） | accel=200（±5%） | 稳态 200 |
  |---|---:|---:|---:|
  | +95 rpm | 1191 ms | **309 ms** | +94（−1.0%） |
  | +29 rpm | 351 ms | **232 ms** | +28（−3.4%） |
  | −57 rpm | 1100 ms | **288 ms** | −57（0.0%） |
  | +191 rpm | 2367 ms | **561 ms** | +186（−2.6%） |
  | −95 rpm | 1212 ms | **309 ms** | −94（+1.0%） |
- **结论**：
  - 0→95 快 **3.9×**、0→191 快 **4.2×**；实际加速度约 **300–370 rpm/s**；
  - accel 参数非线性（10→80 rpm/s，200→~330 rpm/s），200 已接近扭矩/电流限制；
  - 稳态误差由 2–7% 降到 **1–3.4%**；
  - +29 档 t90/t95 落在同一 5 ms 采样点（跳变快），±5% 时间 232 ms 更可靠。
- **烧录异常**：第一次 500 kHz 在 reset 阶段报 `Unable to reset target`，降到 **100 kHz** 重试成功；后续遇到可先降速。
- **收尾**：`NAV_VEL_ACCEL_EMM` 改回 10；`ZDT_SPEED_TEST`/`ACTUATOR_ZDT_VEL` 回 0；生产固件 68120 B，Verified OK。
- **建议**：200 可作为候选默认值，带载后再确认电流/丢步与机构冲击。

## 28. 默认 accel 改 200 + 提速方法写进代码（2026-11-20）

- `App/Nav/nav_cfg.h`：`NAV_VEL_ACCEL_EMM` 10 → **200**，并加注释块：
  - 记录 2026-11-20 实测：accel=10 时 0→95/191 rpm 为 1191/2367 ms；accel=200 为 309/561 ms，稳态 1~3.4%；
  - 列出再提速方法（按代价）：① 母线 12 V→24 V；② 指令平滑/斜率限制；③ 稳态前馈（rpm×1.01~1.03，未启用）；
    ④ 动态 accel（直线 200、ALIGN 100~150）；⑤ 降轮端惯量/负载；
  - 明确警告：不要盲目 255，电流冲击/丢步/打滑会更差。
- `App/Actuator/actuator.c`：多机速度帧下发处加注释，指向上述方法。
- `App/ZDT/zdt_speed_test.h`：记录 accel 10/200 实测与复测步骤。
- **构建**：0 诊断，FLASH **68120 B**（测试宏仍为 0，USART2/总线仍关）。
- **烧录未完成**：改默认后 WCH-Link 从 USB 消失（COM10 也没了），OpenOCD 报
  `unable to find a matching CMSIS-DAP device`；板上仍是上一版生产固件（accel=10），
  总线关闭、不会动电机。等探针重新枚举后补烧。

## 29. 无线串口调试命令 + 开环整场流程 + 急停（2026-11-21）

- **目标**：无 F3 姿态/视觉时，用无线串口（USART1/COM10）跑完整比赛流程；抓取只停 500 ms；
  随时急停；流程不复制、不耦合，以后换真视觉只停 demo 注入。
- **新增**：
  - `Core/Inc/usart.h` / `Core/Src/usart.c`：USART1 **RX 中断 + 128 B 环形缓冲**
    （`UART1_Start_Receive_IT` / `UART1_GetByte` / `USART1_IRQHandler`），`DBG_Init` 里启动；
  - `App/Debug/dbg_cmd.c/h`：行命令解析（不依赖 `%f`/`strtof`）；
  - `App/Mission/mission_demo.c/h`：只给现有 Mission 状态机喂
    `SetVision(0,0,0)`（ALIGN_*）和假任务码（READ_QR），流程本身不动；
  - `mission.c/h`：`Mission_EStop()`（进 FAULT、停底盘）、`Mission_AbortToIdle()`（停车回 IDLE、不重置位姿）、
    `Mission_StateName()`；`mission_motion`：`Mission_OdomSet()`；
  - `FAULT_ESTOP=7`；`App/app.c` 主循环加 `DBG_Cmd_Poll()`、`Mission_DemoPoll()`；
  - `board.c`：`ACTUATOR_ZDT_VEL=1` 时也初始化 USART2（否则发不出多机帧）；
  - `ACTUATOR_ZDT_VEL` 临时改 **1**（测试需要真发总线；正式固件记得改回 0）。
- **命令**（115200 8N1，行尾 `\r`/`\n`）：
  ```text
  h / ?              帮助
  r                  从头跑整场（开环；ALIGN 自动对准、READ_QR 自动喂任务码）
  x                  急停：停底盘、进 FAULT；再 c 回 IDLE
  c                  停车回 IDLE（不重置位姿）
  s                  状态：state/fault/demo/x/y/yaw
  g X Y              开环走到 (m)；需 IDLE/DONE
  o X Y YAWdeg       设当前位姿（开环调路径；busy 时拒绝）
  ```
- **流程**：复用 `IDLE→GOTO_QR→ALIGN_QR→READ_QR→GOTO_RAW→ALIGN_RAW→GRAB→GOTO_PLACE→
  ALIGN_PLACE→PLACE→BATCH_NEXT`，两批后 `GOTO_HOME→DONE`；`GRAB/PLACE` 仍是
  `Actuator_Grab/Place` 的 **500 ms 占位延时**（即“停一下”）。
- **构建**：0 诊断，FLASH **73964 B**，DTCM 5520 B。
- **未烧录**：WCH-Link 仍不在 USB（COM10 也没有）；代码已就绪，插上即可烧。
- **注意**：
  - 开环起点默认 **HOME (2.25,2.25)**；整场 `r` 会回 HOME，调路径用 `o` + `g`；
  - `x` 在 `HAL_Delay(500)` 的视觉/抓取占位里最迟 500 ms 生效；
  - 正式固件把 `ACTUATOR_ZDT_VEL` 改回 0，并保留本命令接口（不接电机时命令只动状态/规划）。

## 30. 四轮地址确认 + 单轮点动命令（2026-11-21）

- **电机标签照片**：`1 LF / 2 RF / 3 LB / 4 RB`，与代码 `NAV_ADDR_LF..RB = 1..4`、
  `Mec_Inv` 轮序（LF/RF/LB/RB）**完全一致**，地址映射无需改。
- `nav_cfg.h` 注释改为“已按标签确认”，并注明转向/辊子朝向仍需实测。
- **新增串口命令** `j A RPM MS`：只给 A 轮 rpm、其余 0，走多机帧；
  `RPM` 可为负（反转），`MS` 1..5000，运行中需先 `x`。用于逐个确认转向/地址。
- **构建**：0 诊断，FLASH **74620 B**，DTCM 5520 B。
- **未烧录**：WCH-Link 仍不在 USB。
- **待确认**：
  1. 逐轮 `j 1 20 800` … `j 4 20 800`，确认“正转 = 车前进方向”；
  2. 若某轮方向相反：优先调电机相线/接线，或在代码加“逐轮 dir 取反”掩码；
  3. 辊子朝向（麦轮 X 布局：LF/RB 与 RF/LB 手性不同）需目视确认，
     否则直行正常但横移/自转会错。

## 31. 左右镜像安装的方向修正（2026-11-21）

- **现象**：整场开环能到 DONE，但车实际原地打转；用户确认左右电机是**镜像放平安装**，
  同一个“正转”在左右两侧对应轮子的前进/后退相反。
- **原因**：原代码四轮都用同一方向约定，没有按安装侧取反。
- **改动**：
  - `nav_cfg.h` 增加 `NAV_WHEEL_DIR_INV`（bit0 LF / bit1 RF / bit2 LB / bit3 RB，默认 0）；
  - `actuator.c` 增加 `Actuator_SetDirInv/GetDirInv`，`stash_wheels` 按掩码异或 dir；
  - `dbg_cmd.c` 增加运行时命令 `k MASK`（只影响 `v`/Nav，不影响 `j` 原始点动）。
- **用法**：架空 `v 0.1 0 0 1000` 前进；若打转，先 `k 10`（RF+RB 取反）再试，
  不行再 `k 5`（LF+LB）；哪组直行就定哪组。定位后把掩码写回 `NAV_WHEEL_DIR_INV`。
- **构建**：0 诊断，FLASH **75628 B**。
- **未烧录**：WCH-Link/COM10 仍不在。
- **注意**：直行修好后若横移/自转仍错，是辊子手性装错（不是方向取反能修的）。

## 32. 默认方向掩码定为 0x05（2026-11-22）

- 实车约定：右侧 **2 RF / 4 RB** 用 `dir=0` 为前进；左侧 **1 LF / 3 LB** 需要 `dir=1`。
- `NAV_WHEEL_DIR_INV` 默认由 0 改为 **0x05**（bit0 LF + bit2 LB，左侧取反）；
  前进时实际下发：A1/A3 dir=1，A2/A4 dir=0。
- 一个数即可整体翻转：`0x05` ↔ `0x0A`；`0x00` 全不取反，`0x0F` 全取反。
- 运行时 `k MASK` 可临时改（掉电恢复宏值）。
- **同时关闭 `ACTUATOR_ANGLE_POLL`（默认 0）**：未使用的 0x36 轮询会占用协议请求，
  导致 `zdt_cmd_raw` 返回 `ZDT_ERR_BUSY`，并和 50 ms 速度帧抢总线（疑似“某台迟钝”的原因）。
- 构建：0 诊断，FLASH **78368 B**。
- **未烧录**：WCH-Link/COM10 又消失。
- 注意：`f` 是 raw dir=0（绕过掩码），验证修正后的前进要用 `v 0.1 0 0 1000`。

## 33. A2/A3 无应答定位（2026-11-22）

- 新增串口命令 `n`：扫描地址 1..8 读 0x1F。
- **实测结果**：
  ```text
  A1 OK fw=103 rx_len=7
  A2 FAIL st=3 rx_len=1
  A3 FAIL st=3 rx_len=1
  A4 OK fw=103 rx_len=7
  A5..A8 FAIL st=3
  ```
- `f 30 1500`（inv=0x5，计算后的全正转）：`spd A1=-30 A2=0 A3=0 A4=30`；
  说明方向掩码对 A1/A4 已正确（左侧取反、右侧正转），A2/A3 没有在总线上。
- `d`：A1/A4 正常（ver=103、V≈12.0/12.1 V、temp 24°C）；A2 偶发一次 flag 其余超时，A3 全超时。
- **结论**：不是方向问题，是 **A2/A3 的地址/连线/供电**；先查 12V、总线插头/级联，再单台隔离扫描。
- 构建：**78728 B**，已烧录（`reset_config none`）。
- 下一步：A2/A3 能回 `n` 后，重跑 `f 30 1500`，期望 `A1=-30 A2=+30 A3=-30 A4=+30`。
- **补充（同日）**：复扫 `n` 时 **A1–A4 全部 OK fw=103**（A3 地址/接线其实通了）；
  `f 30 1500` 仍为 `A1=-30 A2=+30 A3=0 A4=+30`，A3 读回 0。
  已给 `f` 的读速加重试+状态打印，用于区分“A3 真没转”还是“读速漏了”。
- 串口模块在 `j 3` 时再次写阻塞，需拔插无线 USB 后复测。

## 34. 全正转复测：只有 A4 执行（2026-11-22）

- 悬空、多次 `f 30 1500`（inv=0x5）：`spd A1=0 A2=0 A3=0 A4=29`；
- 同时 `n` 扫描：A1/A2/A4 OK fw=103，A3 FAIL；
- 说明 4 字节版本查询能通，但 **37 B 多机速度帧在 A1/A2/A3 上没有执行**（或 enable 帧丢失）。
  疑似长帧在接线/共地不良时被破坏；A4 这一路线质量最好。
- **软件对策（待烧录）**：把 00 AA 多机帧改为逐地址单帧（4 B）下发，或重复 enable/velocity；
  短帧抗干扰更强。需要 WCH-Link 恢复后才能烧。
- 硬件仍应先查 A1/A2/A3 的插头/共地/12V，否则软件也救不了。

## 35. 方向掩码最终确认 0x0A（2026-11-23）

- 实车确认：**1(LF)/3(LB) 用 dir=0，2(RF)/4(RB) 用 dir=1**，小车才是正 X 前进。
- `NAV_WHEEL_DIR_INV` 默认改为 **0x0A**（右侧取反）；烧录后 `k` 显示 `dir_inv=0xA`。
- `v 0.1 0 0 1200` 实测小车**正 X 前进正常**。
- 构建：FLASH 78856 B，Verified OK。
- 下一步：验证 `v 0 0.1 0 1000`（左移）与 `v 0 0 0.3 1000`（逆时针），再跑整场 `r`。

## 21. 3 cm 偏差工况测试（2026-11-20）

- **需求**：小车定位/控制可能有 3 cm 偏差，验证规划路径会不会压进实际禁区。
- **方法**：
  - `tests/nav/nav_mirror_test.py` 增加偏差工况：路径每 1 cm 采样点按法向 ±30 mm 取最坏偏移，用固定 0.15 m 车体半径的“实际碰撞区”（raw 禁区 + 0.15）判定是否碰。
  - `nav_cfg.h` 的 `NAV_ROBOT_R_M` 改为可 `-D` 覆盖（默认仍 0.15，行为不变），用于对比 0.18 余量。
  - `nav_host_test.c` 增加第二参数 `dev_mm`（默认 30）和同样的偏差统计。
- **结果（镜像，20000 随机起点；默认已改 R=0.18）**：
  - 基础工况：自由起点 10822 全部规划成功、0 穿禁区；禁区/余量带起点 9178 全部正确拒绝；最小离禁区 30.0 mm；临时障 89 条绕行 0 失败。
  - 3 cm 偏差工况（2000 自由起点，最坏法向 ±30 mm）：
    - R=0.15：有效路径 1088，碰禁区 759（69.8%），最大穿入 30.0 mm；路径最小间隙 median 0.0 mm；
    - **R=0.18（当前默认）**：有效路径 1083，碰禁区 **0**，最大穿入 0；路径最小间隙 median **32.5 mm**，≥30 mm 1081/1083；
    - R=0.19：最小间隙 median 42.8 mm，全部 ≥30 mm；46 个起点落在 4 cm 余量带内被拒。
- **场地几何**：原始禁区 0.45 m 方障，两个方向间隙 **0.40 m**（1.00→1.40）；R=0.18 时车心走廊 0.04 m，部分路线会选外圈（更短），仍安全。R=0.20 时走廊为 0，可用窗口 0.18–0.19。
- **结论**：默认改 `NAV_ROBOT_R_M=0.18` 后，最坏 3 cm 偏差不碰禁区；代价是起点离禁区 15–18 cm 会被拒绝规划（需上层策略）。
- **现状**：默认仍 0.15，只加入测试能力；是否改默认待定。
- **编译验证**：`nav_host_test.c` 在默认与 `-DNAV_ROBOT_R_M=0.18f` 两种配置下 ARM 编译均 0 警告（4572/4696 B 目标文件）。
