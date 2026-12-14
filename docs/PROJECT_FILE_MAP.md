# H723 工程文件地图（2026-11-20）

> 活动工程：`D:\STM32CubeIDE\STM32H723-550MHZ-run`。
> 当前：P0–P3 完成；P11.0/P11.1 代码落盘、构建通过；P4/P5/F3-Pose 预留代码**已写未调用**（未烧录）；
> OLED/LCD/HC05 **不移植**（仅保留空目录）；P2 ZDT 暂停（等厂家）。

## 1. 目录树

```text
STM32H723-550MHZ-run
├─ Core
│  ├─ Inc
│  │  ├─ main.h
│  │  ├─ usart.h
│  │  ├─ stm32h7xx_hal_conf.h
│  │  └─ stm32h7xx_it.h
│  └─ Src
│     ├─ main.c                 # 时钟/MPU/HAL/Board_Init/App_Init/App_Loop
│     ├─ usart.c                # USART1/2、UART7(460800 姿态)、USART6；USART2 函数未调用
│     ├─ stm32h7xx_it.c         # 系统 IRQ（TIM6 在 App/CtrlTick）
│     ├─ system_stm32h7xx.c
│     ├─ sysmem.c
│     └─ syscalls.c
├─ BSP
│  ├─ Board
│  │  ├─ board.c/h              # 心跳/DWT/DBG/UART7/USART3/CtrlTick；PA0 EXTI 已写未调用
│  │  ├─ board_pins.h           # 扩展板 V2.0 引脚（唯一源）
│  │  └─ bsp_delay.c/h          # DWT 微秒延时
│  ├─ Debug
│  │  └─ dbg.c/h                # USART1 调试
│  ├─ Pose
│  │  └─ pose_link.c/h          # F3-Pose AA55 帧解析（UART7 460800）+ 局部→场地变换；已接 Mission odom
│  ├─ Vision
│  │  └─ vision_link.c/h        # 视觉串口 <> 帧（USART3 115200）：任务码 + 视觉偏差
│  ├─ Servo
│  │  └─ servo.c/h              # TIM3 三路 50 Hz（PC6/PC8/PC7）+ Servo_Grab()；未调用
│  ├─ OLED / LCD / HC05         # 目录保留（空）：用户决定不移植
│  ├─ Gyro                      # 目录保留（空）：GyroUART 占位已删除
│  └─ Selftest
│     └─ selftest.c/h           # PB2 心跳/1 s tick
├─ App
│  ├─ app.c/h                   # BOOT；视觉回调注册 + VisionLink_Poll + Mission 主循环/自检
│  ├─ Actuator
│  │  └─ actuator.c/h           # 轮系/夹爪接口（总线默认关）
│  ├─ CtrlTick
│  │  └─ ctrl_tick.c/h          # TIM6 50 ms（P3）
│  ├─ Mecanum
│  │  └─ mecanum.c/h            # 麦轮正逆解
│  ├─ Mission
│  │  ├─ mission.c/h            # 整场状态机
│  │  ├─ mission_cfg.h          # 时限/阈值/几何/开关
│  │  ├─ mission_motion.c/h     # 超时三函数 + GOTO/NUDGE + 外部姿态里程计（PoseLink）
│  │  ├─ mission_taskcode.c/h   # 任务码解析（显示受宏控制）
│  │  ├─ mission_waypoints.c/h  # 站点表 + 上下文解析
│  │  └─ mission_selftest.c/h   # 整场固定输入自检（默认 0）
│  ├─ Nav
│  │  ├─ nav.c/h                # 跟踪运行时
│  │  ├─ nav_cfg.h / nav_types.h
│  │  ├─ nav_global.c/h         # 可见性图 + Dijkstra + Vref/Project
│  │  ├─ nav_slip.c/h           # 摩擦圆限加速度
│  │  └─ nav_selftest.c/h       # 地图/路径自检（默认 0）
│  └─ ZDT
│     ├─ zdt_protocol.c/h       # 单环 + 0x1F 扫 0x6B（P2）
│     ├─ zdt_cmd.c/h            # 全量 API；版本 8 字节解析（P2）
│     ├─ zdt_angle_poll.c/h     # 4 地址轮询
│     └─ zdt_bus_test.c/h       # 地址 2、DBG；当前未调用
├─ Drivers
│  ├─ CMSIS
│  └─ STM32H7xx_HAL_Driver
├─ project
│  ├─ CMakeLists.txt
│  ├─ STM32H723XG_FLASH.ld      # .dma_buf @ RAM_D2
│  ├─ CMakePresets.json
│  └─ build/Debug/…elf          # 当前固件
├─ tests
│  └─ nav
│     ├─ nav_host_test.c         # 真代码主机测试（gcc/clang）
│     ├─ nav_mirror_test.py      # float32 镜像（无主机编译器时用）
│     └─ README.md
├─ docs
│  ├─ H723_MIGRATION_MASTER_PLAN.md
│  ├─ H723_MIGRATION_LOG.md
│  ├─ PERIPHERALS.md
│  ├─ CODE_REVIEW_CHECKLIST.md
│  ├─ PROJECT_FILE_MAP.md       # 本文件
│  ├─ H723_HANDOFF_20261119.md  # 历史交接
│  └─ proposals/
│     ├─ P1.2_USART2_DRAFT.md
│     └─ P2_ZDT_DRAFT.md
└─ .vscode/…
```

## 2. 当前有效模块

| 模块 | 文件 | 状态 |
|---|---|---|
| 时钟/启动 | `Core/Src/main.c`、`system_stm32h7xx.c` | 550 MHz 稳定 |
| 调试串口 | `BSP/Debug/dbg.c/h`、`Core/Src/usart.c` USART1 | 115200，P1.1 |
| DWT | `BSP/Board/bsp_delay.c/h` | 1 µs，P0.5 |
| 心跳/自检 | `BSP/Selftest/selftest.c/h`、`board.c` | PB2 500 ms、1 s tick |
| UART7 / CN5 | `Core/Src/usart.c` UART7 + `BSP/Pose` | **460800**，F3-Pose 姿态帧；`POSE_LINK_DEBUG=0` |
| USART6 | `Core/Src/usart.c` USART6 | 物理层，P1.4；HC05 不做，空闲 |
| TIM6 50 ms | `App/CtrlTick/ctrl_tick.c/h` | P3；CtrlTick 现由 Nav 消费 |
| 主循环 | `App/app.c` | `VisionLink_Poll(); Mission_CommPoll(); Mission_Step();` + Selftest |
| 地图 | `App/Mission/mission_waypoints.c/h` | P11.0，构建通过 |
| 路径规划 | `App/Nav/nav_global.c/h`、`nav_cfg.h`、`nav_types.h` | P11.0，构建通过 |
| 路径跟踪 | `App/Nav/nav.c/h`、`nav_slip.c/h` | P11.0，构建通过 |
| 麦轮解算 | `App/Mecanum/mecanum.c/h` | 纯数学，构建通过 |
| Mission | `App/Mission/mission.c/h`、`mission_motion`、`mission_taskcode` | P11.1；odom 用外部姿态 |
| 执行器 | `App/Actuator/actuator.c/h` | P10 依赖落盘；`ACTUATOR_ZDT_VEL=0` |
| 伺服（未调用） | `BSP/Servo/servo.c/h` | TIM3 274/19999 + `Servo_Grab()`；等硬件 |
| 姿态接收 | `BSP/Pose/pose_link.c/h` | F3-Pose AA55 帧；已接 UART7 RX + Mission odom |
| 视觉串口 | `BSP/Vision/vision_link.c/h` | USART3 115200 `<T…>`/`<V…>` → Mission |
| 按键 EXTI（未调用） | `BSP/Board/board.c/h` | PA0 初始化 + 回调注册 |
| ZDT | `App/ZDT/*` | 代码落盘；**未调用**，P2 暂停 |

## 3. 暂停/未启用

| 项 | 文件 | 说明 |
|---|---|---|
| USART2 ZDT | `Core/Src/usart.c` USART2 函数 | `Board_Init` 未调用；PD5/PD6 高阻 |
| ZDT 总线 | `App/Actuator/actuator.c` | `ACTUATOR_ZDT_VEL=0`，速度只逆解不上总线 |
| ZDT 测试/轮询 | `App/ZDT/zdt_bus_test.c`、`zdt_angle_poll.c` | 无调用；恢复见 handoff §5 |
| USART6 | 空闲 | HC05 不做（`BSP/HC05` 目录为空） |
| UART4 结构电机 | 未实现 | 暂不做 |
| OLED / LCD | 目录保留（空） | 用户决定不移植；`MISSION_USE_DISPLAY=0` |
| 按键 EXTI | `BSP/Board/board.c/h` | 代码已写（PA0），`Board_Init` 未调用 |
| 舵机 TIM3 | `BSP/Servo/servo.c/h` | 代码已写，`Board_Init` 未调用 |

## 4. 构建/烧录

- 构建目录：`project/build/Debug/`。
- 当前产物：`STM32H723-550MHZ-run.elf/.bin/.hex`。
- 当前大小：FLASH **68120 B**，DTCM **5272 B**，RAM_D2 992 B。
- 烧录：WCH-Link CMSIS-DAP @ 500 kHz；`program … verify reset exit`。
- 调试：COM10（WCH-Link UART）→ USART1 PA9；BOOT 行 + `tick=1000`（1 s）；`t6 dt=` 已移除。
- 自检开关：`NAV_SELFTEST`（nav_selftest.h）、`MISSION_SELFTEST`（mission_selftest.h），默认均 0。

## 5. 外部参考

| 路径 | 用途 | 注意 |
|---|---|---|
| `D:\STM32CubeIDE\STM32-VScode-chassis_run` | F407 原工程 | 只读；不要 clean/checkout |
| `D:\STM32CubeIDE\STM32RUN` | 旧 H723 64 MHz 点灯 | **不要用** |
| `D:\硬件资料\ProPrj_STM32H723ZGT6加拓展版V2.0_copy1_2026-11-15.epro2` | 扩展板 V2.0 原理图 | 只读 |
| `D:\BaiduNetdiskDownload\…` | ZDT 固件/工具 | 只读；等厂家 |

## 6. 当前改动点（相对 F407 参考）

- H7 时钟/定时器全部按 550 MHz 重算（TIM6 PSC=27499/ARR=499；TIM3 PSC=274/ARR=19999，未调用）。
- UART/DMA 缓冲放 `.dma_buf`（RAM_D2，0x30000000）；DTCM 不放 DMA。
- HAL handle 私有在 `usart.c`/`ctrl_tick.c`；头文件只露函数/缓冲。
- ZDT 收包改单环 + 0x1F 扫 0x6B；`ZDT_ReadVersion` 兼容 V1.0.3/V2.0.6。
- USART2 暂关；PD5/PD6 高阻；等 ZDT 电机。
- Mission/Nav/Mecanum 参数与 F407 一致；H723 三个开关默认 0：
  `MISSION_USE_DISPLAY=0`、`MISSION_FAKE_IO=0`、`ACTUATOR_ZDT_VEL=0`。
- 陀螺 `GyroUART` 占位已删除；`Mission_OdomReset` 用 `PoseLink` 把 F3 局部系映射到 `WP_HOME`，`Mission_MotionPoll` 有姿态时丢弃 Nav 开环积分。
- 规划安全半径 `NAV_ROBOT_R_M=0.18`（车体 0.15 + 3 cm 余量，2026-11-20）；3 cm 偏差测试见 `tests/nav`。
- `App_Loop` 不再打印 `t6 dt=`：CtrlTick 由 `Mission_MotionPoll` 内的 Nav 消费。
- P4/P5 代码已写未调用：`Servo_Init()`、`Servo_Grab()`、`Board_StartBtnInit()` 都没接到主流程。
- 串口调试：`MISSION_DEBUG=1` 打 `[ms] state=…`；`POSE_LINK_DEBUG=1` 打 `[pose]`；`VISION_DEBUG=1` 打 `[vis]`（默认全 0，除 MISSION_DEBUG）。
- P11.0/P11.1 内容级整改：超时 if→表、状态名→表、ALIGN 三段→`align_step()`、Vref 三循环→`nav_seg_at()`、`nav_clear_speed()` 去重、`fmaxf/fminf` 等（语义不变）。
