# STM32H723 550 MHz 底盘迁移总计划（F407 → H723：功能迁移 + 代码内容整改）

> **2026-11-20 状态：P0–P3 完成；P4 伺服下一步；P2 ZDT 暂停（电机等厂家）。当前交接见 `H723_PORT_AI_HANDOFF.md`。**
> 状态：2026-11-19 经用户批准。
> 执行方式：逐子计划提交审批；本文件是唯一总计划；子计划记录与整改证据见 `docs/H723_MIGRATION_LOG.md`。
> 代码内容整改要求见 §2.1/§3；串口与 ZDT 提前见 §1.5。

---

## 1. 目标、完成定义与边界

### 1.1 目标
在已验证的 550 MHz H723 工程上，复现 F407 底盘全部功能，并把迁移到的每个模块的代码内容改到“简单、明了、读得懂”：
- 功能：三路 UART（陀螺 / HC05 / ZDT）、ZDT 指令层、TIM6 50 ms、TIM3 三路 50 Hz 舵机、PA0 EXTI、OLED、4.0" LCD、麦轮/执行器、Mission/Nav。
- 代码：原 F407 只作为**行为参考**，不作为风格参考；迁移后的 H723 代码要符合第 3 节的可读性标准。

### 1.2 完成定义（全部满足才算完成）
1. 上述功能在 H723 上运行，固定输入/固定任务与 F407 行为一致（时间容差内）。
2. 连续 30 min 整机任务无 HardFault、无异常复位、通信无持续丢帧。
3. 构建干净（0 error，警告逐条记录），烧录 verify 通过。
4. `main.c` 无业务/测试代码；测试代码全部在 `BSP/Selftest` 或宏内；引脚只有 `board_pins.h` 一个源。
5. 每个迁移模块通过第 3 节可读性检查：无重复大段、无死代码、单位/注释清楚、数据/分支组织合理、读代码不需要跨 3 个文件跳。
6. 每个模块有“整改清单 + 行为等价证据”，写进 `docs/H723_MIGRATION_LOG.md`。
7. F407 当前工作区未被修改（哈希清单对比一致）；550 时钟/选项位/缓存未被改动。
8. `docs/PERIPHERALS.md`、`docs/H723_MIGRATION_LOG.md`、`H723_PORT_AI_HANDOFF.md` 全部更新。
9. 第 2 节约束清单逐项自检通过。

### 1.3 本次做什么 / 不做什么
**做：**
- 按模块迁移 + **内容级整改**（控制流、重复代码、命名、注释、魔法数、表/状态组织、错误路径）。
- 保留 BSP/App/Core 分文件、对外 API、数据流、协议、任务参数、安全保护。
- 串口与 ZDT 指令提前（见 1.5）。
- 大模块整改前先给你看“函数清单/目标结构”，批准后再动手。

**不做：**
- 不整体重写架构、不一次性替换工程、不改对外 API（除非单独批准）。
- 不改算法、协议语义、任务参数、控制参数。
- 不做无关模块的顺手改、全仓库风格统一、仓库清理。
- 不动 550 的 PLL/VOS0/总线/`FLASH_LATENCY_3`/`CPU_FREQ_BOOST`/MPU/缓存。
- 不做 RTOS、DMA 重构、LCD DMA 优化、新框架/新生成器。
- 不修 F407 的已知 bug（除非阻塞迁移，单独审批）。

### 1.4 两个参考
- **行为参考**：`D:\STM32CubeIDE\STM32-VScode-chassis_run` 的**当前工作区**（不是 git HEAD；工作区有未提交修改，不能 `git clean`/`git checkout`，迁移前做哈希清单 + zip 快照）。
- **风格参考**：`App/Mission/mission_waypoints.c`：
  - 数据表 `MISSION_WP[WP_COUNT]` 集中 + 每行中文注释；
  - `mission_pose_t` 字段写明单位（m / rad / valid）；
  - `mission_wp_id_t` 枚举做下标；
  - `Mission_ResolveGoto()` 用短 switch 直接返回表项，非法上下文返回 invalid；
  - `place_with_ring()` 只做一件小事；
  - 文件头说明“改场地主要改表”。
  - 这就是“内容整改”的样板：**数据收敛成表/枚举，解析函数短，单位/坐标/无效值写清楚，重复分支消失**。

### 1.5 新顺序（串口与 ZDT 提前）
```text
P0 基线/工程准备
P1 串口（USART1 调试 + 1 ms + USART2(ZDT) + UART7(陀螺) + USART6(HC05) 物理层）  ← 提前
P2 ZDT 指令（基线 → zdt_protocol 整改 → zdt_cmd 整改 → 角度/多机/总线）      ← 提前
P3 TIM6 50 ms
P4 TIM3 三路舵机
P5 PA0 EXTI
P6 OLED
P7 LCD
P8 HC05/BT 协议
P9 陀螺协议
P10 Mecanum/Actuator
P11 Mission（P11.1）+ Nav（P11.2）
P12 整机验收/收尾
```
其余仍按交接文档 §6 的顺序；只把串口物理层和 ZDT 指令层提到最前。HC05/陀螺的**协议层**默认留在 P8/P9；如果你也想提前，可以直接挪到 P2 之后，不影响其他阶段。

---

## 2. 自我约束（先看这一节）

### 2.1 代码内容整改要求（2026-11-19 追加，优先级最高）

**定调**：原代码是**功能正确性参考**，不是**风格/可读性参考**。迁移 = 行为迁移 + 内容整改。迁移完的代码不能是 F407 的复制粘贴版。

**冻结（不许改）：**
- 模块划分（BSP/App/Core）、文件职责、对外 API/函数名/类型、数据流、协议帧、任务参数、控制参数、安全保护。
- 一旦需要动这些，必须先作为“思路级提案”单独批准。

**要求整改（默认做）：**
- 函数内部结构、控制流、提前返回、嵌套深度；
- 重复代码/复制粘贴分支/重复状态拷贝；
- 命名、单位、魔法数（改宏/枚举/表）；
- 状态机/长 switch/长 if 的组织（表驱动、状态枚举、短 case、helper）；
- 注释（中文，解释“为什么/硬件约束/单位”，不写废话）；
- 错误路径/返回值统一；
- 文件内分区（按功能加段落标题，不新增碎片文件）。

**内容级 vs 思路级：**
- **内容级（默认做）**：同一个算法/协议/调度下，把实现整理简单；例如把 `mission_waypoints` 的散判断收敛成表 + 解析函数；把陀螺 4 段重复 case 收敛成“校验 + 解码”；把 ZDT 重复组帧收敛成 helper。
- **思路级（先提案，批准才做）**：换算法、换数据结构、换调度、改协议实现、跨模块搬代码。提案要写动机/影响面/风险/验收；默认不做。

**先测后改：**
- 有硬件的模块：先建立行为基线（F407 实机或已知输入），再整改，整改后重测。
- 暂时测不到的：先原样移植/包一层跑通，等有测试手段再整改；**不是永远不改**。
- 整改后必须重测；没有行为证据的整改不算完成。

**与交接文档的关系（写进文件时保留这段）：**
- §2.1“不整体重写”仍然有效，但只限制**架构/接口/一次性重写**；模块内容按本节整改。
- §9.4“不能测试的代码不要重写，先包一层”仍然有效，但理解为**先包一层跑通，测到后再整改**，不是禁止整改。
- §2.2/§2.3/§9.7/§9.8 仍然有效：不为“短”机械拆分，不为“短”删安全保护。

**整改报告必须包含：**

| 项 | 内容 |
|---|---|
| 原文件/行数 → 新文件/行数 | 不设行数目标，只记录 |
| 改动类型 | 内容级 / 思路级（已批准） |
| 主要整改 | 例如：表驱动、去重、提前返回、状态机收敛、单位注释 |
| 删掉的重复/死代码 | 具体位置/原因 |
| 保留的接口/保护 | API、限幅、边界、校验、超时 |
| 行为证据 | 测试项/结果（回环/电机/示波器/固定输入） |
| 与 `mission_waypoints.c` 对照 | 表/枚举/单位/短解析/无效值，哪些适用 |
| 未做/待定 | 留给后续子计划或需要你决定 |

### 2.2 来自交接文档 §2（用户偏好/约束）的硬限制

| # | 我给自己定的限制 | 落地检查 |
|---|---|---|
| 2.1 | 不整体重写架构/接口/文件划分；模块内容按 2.1 整改；一次一个模块 | 子计划文件清单；diff 中不得出现 API 改名/文件合并 |
| 2.2 | “短”=逻辑简单，不机械拆分；80–120 行清晰函数可接受 | 不新增 one-function 文件；不按行数硬拆 |
| 2.3 | 去掉无意义保护，保留必要保护 | 不新增重复校验/空 wrapper；限幅/越界/校验/超时逐项检查 |
| 2.4 | 文件按职责，不按行数 | 整改不制造碎片文件；一件事不拆多文件 |
| 2.5 | `main.c` 干净 | 只留 CubeMX 骨架 + `Board_Init/App_Init/App_Loop` |
| 2.6 | 测试代码隔离 | LCD/舵机/总线测试进 `BSP/Selftest` 或宏；生产启动不调用 |
| 2.7 | 一步一步 | 一次只动一个模块；编译/烧录/验收后才下一个；子计划审批 |
| 2.8 | 中文注释/中文标签 | 新增/修改代码中文注释；JSON/JSONC 用 UTF-8 写后回读校验 |
| 2.9 | 先止血，不为了好看大改 | 不动 F407；不动 550 时钟/选项位/缓存；不顺手重构 |
| 2.10 | 可读性判据 | 读代码不需要跨 3 个文件跳；拆完更难懂就回退 |

### 2.3 来自交接文档 §9（硬提醒）的限制

| # | 限制 | 落地 |
|---|---|---|
| 9.1 | 不全量重构 | 无“重写整个工程”阶段；只有逐模块整改 |
| 9.2 | 中文 JSON 必须 UTF-8 + 校验 | 改配置后回读检查 JSONC/中文 |
| 9.3 | 不同时改“芯片+架构+协议” | 顺序：物理层 → 协议层 → 应用层；每步只动一个变量 |
| 9.4 | 不能测的先包一层 | 先跑通，测到后按 2.1 整改；整改后重测 |
| 9.5 | 550 条件必须同时满足 | 只读确认，不改 |
| 9.6 | 电源没修好前不用 HardFault 判断 550 | P0 电源门禁 |
| 9.7 | 不机械按行数拆 | 同 2.2 |
| 9.8 | 安全保护必须保留 | 同 2.3 |

### 2.4 交接文档 §5 列出的 F407 已知问题：不原样搬

| # | 问题 | 处理 |
|---|---|---|
| 5.1 | main 里混 LCD 自检/OLED 测试/舵机动作 | 全部进 `BSP/Selftest` + 宏 |
| 5.2 | 主循环末尾 `Servo_SetAllAngle(60.0f)` | 不移植；`App_Loop` 不写舵机 |
| 5.3 | 上电舵机 90°→30°→60° | 不移植；只 `Servo_Init()` 回中位 |
| 5.4 | 引脚散落在 .ioc/board_pins/gpio/servo/lcd/OLED | `board_pins.h` 唯一源 + `docs/PERIPHERALS.md` |
| 5.5 | `gpio.c` 反向依赖 `mission.h` | board 层回调注册，BSP 不 include App |
| 5.6 | 编码不统一 | 已核对 F407 的 App/BSP/Core 源文件全部 UTF-8 无 BOM；保持 UTF-8，不批量转码 |
| 5.7 | 仓库垃圾 | 只搬必要源码/文档；不搬 build/日志/抓包/.bak |
| 5.8 | **原代码可读性差**（用户 2026-11-19 追加）：文件长、同构函数多、重复分支、魔法数、嵌套深、单位不清 | 按第 3 节标准整改；`mission_waypoints.c` 为样板 |

### 2.5 交接文档 §4（移植要点）的硬约束

| # | 约束 | 落地 |
|---|---|---|
| 4.1 | 定时器不能照抄 F407 | TIM6 `PSC=274, ARR=49999`；TIM3 `PSC=274, ARR=19999` |
| 4.2 | DMA/DMAMUX 必须重配，先关缓存 | H7 DMA 用 `Init.Request`；DMA 缓冲放 D2 SRAM；**DTCM 不能被 DMA 访问，必须避开**；D-Cache 保持关闭 |
| 4.3 | 引脚必须按 H723 板确认 | 默认镜像 F407，逐脚核对后再接 |
| 4.4 | 软件延时必须重算 | OLED 用 DWT 微秒；LCD SPI 重新分频；UART 波特率 HAL 计算 |

### 2.6 我追加的执行约束（门禁/证据/回滚）

| # | 限制 |
|---|---|
| A1 | F407 只读：迁移前后做源码树哈希清单（排除 build）对比；不执行 git clean/checkout/commit；当前工作区是参考 |
| A2 | 子计划逐个审批：一次一个；大模块先交“函数清单/目标结构”再动手 |
| A3 | 没有可观测验收的子计划不做 |
| A4 | 一次只开一个外设；DMA 未验证不开第二个；D-Cache 不打开 |
| A5 | 不猜硬件：引脚、供电、接线、模块由你确认；软件不伪造通过 |
| A6 | 失败即停：记录证据，不靠改代码掩盖；上报后再决定 |
| A7 | 不扩大范围：整改只限本子计划的模块；顺手改一律不做 |
| A8 | 复用现有函数/结构；不引入新库/新抽象/新生成器 |
| A9 | 可回滚：P0 全量备份；每阶段前后留备份；链接脚本/.ioc 单独备份 |
| A10 | 每个子计划留证据：构建/烧录/串口/示波器/SWD/map，写入迁移日志 |
| A11 | 汇报格式：改动文件 / 整改清单 / 行为证据 / 风险 / 下一步；不贴大段代码 |
| A12 | 每次汇报对照第 2 节自检，违反项必须说明 |
| A13 | 整改不改变对外 API/协议/任务参数/安全保护；要改先提案 |
| A14 | 思路级提案单独列出（动机/影响/风险/验收），默认不做 |
| A15 | 大模块（ZDT/Mission/Nav/LCD）整改前先给你看整改方案，批准后再写 |
| A16 | 整改后必须重测；没有行为证据的“优化”不算完成 |
| A17 | 大段移植（>100 行/整模块）先给用户看简化后的函数清单+关键代码/差异，确认“确实简单了”后再写入；禁止先写后审 |
| A18 | 结构体/枚举克制：只在确实属于一类、放一起更好理解时使用；不为单值/无关状态/一次性参数造 struct/enum；HAL handle private |

### 2.7 违反处理
停止当前子计划 → 回滚到上一个备份点 → 记录原因 → 重新提交子计划；带着违反项不继续。

---

## 3. 可读性标准与整改方法

### 3.1 检查表（每个模块都要过）
1. 函数从上到下一根主线；提前 return 代替深嵌套。
2. 重复 ≥3 行的同构代码 → 提取；不为 2 行搞 wrapper。
3. 魔法数 → 宏/枚举/表；单位写进名字或注释（ms/µs/m/rad/rpm/0.1rpm）。
4. 长 if/else/switch → 表/状态枚举/短 case/helper；不为“短”把函数切碎。
5. 删死代码、不可能分支、冗余状态拷贝、重复参数校验。
6. 保留限幅、数组边界、通信校验、超时、硬件错误恢复。
7. 命名统一：模块前缀 + 小写下划线；布尔/单位/范围清楚。
8. 注释中文，解释“为什么/硬件约束/单位”；文件头写职责。
9. 数据表集中 + enum 下标 + 行列注释（参考 `MISSION_WP[]`）。
10. 错误路径统一：一套返回码/一个出口，不每函数各写一套。
11. 可读性验收：不跨 3 个文件跳；一眼看出数据流。
12. 行为证据：回环/电机/示波器/固定输入，整改前后一致。

### 3.2 样板：`mission_waypoints.c`
- 把“站点坐标”收进 `MISSION_WP[]` 表，下标用 `mission_wp_id_t` 枚举；
- `mission_pose_t` 每个字段写单位/含义；
- `Mission_ResolveGoto()` 只做“上下文 → 表项”的短解析，非法返回 invalid；
- `place_with_ring()` 只做环偏移；
- 文件头写清坐标系、场地约定、“改场地主要改表”。
→ 迁移时同类数据/分支都按这个思路收：**数据进表、解析短、单位清楚、无效值明确**。

### 3.3 典型问题与整改方向（示例，具体在每个子计划里细化）

| 模块 | 现状（行数约） | 主要问题 | 整改方向 | 行为验收 |
|---|---|---|---|---|
| `zdt_cmd.c` | ~900 | 大量同构命令函数、手拼 `pl[]`、读命令重复等待/解析 | 统一 `zdt_build/send` helper；读命令用 typed helper/表；分组保留 API | ZDT 电机读写/多机 |
| `zdt_protocol.c` | ~680 | 字节环 + 帧队列 + wait 三套收包路径，状态分散 | 收敛成一条 RX 流程 + 明确 wait 状态；去掉不再需要的后备路径（先测） | 总线帧/IDLE/超时 |
| `GyroUART.c` | 205 | 4 个几乎相同的校验/case 块 | `gyro_validate_frame()` + 一个 decode switch | 回环/陀螺帧 |
| `HC05.c` | 329 | TX busy/pending 状态 + 环形 RX 交织 | 单一 pending 槽/明确状态；保留 DMA 行为 | 蓝牙帧/回环 |
| `mission.c` | 568 | 长 switch、重复 `Mission_TimeoutAct/Start`、状态体混在一起 | 每状态短 helper/表；超时调用收敛；不改状态语义 | 固定输入/FAKE_IO |
| `nav_global.c` | 628 | 几何/可见性重复、单位不清 | 几何 helper；单位/常量命名；不改算法 | 固定地图/路径 |
| `lcd.c` | 639 | 行发送/填充循环重复、颜色魔法数 | `lcd_send_rows()`/`lcd_fill()` helper + 颜色宏；保留字库 | 480×320 显示 |
| `OLED.c` | 264 | 位翻转 I2C + 重复写循环 | start/stop/write helper；保留协议；DWT 延时 | OLED 显示 |
| `actuator.c` | 171 | 3000/60/2π 魔法数 | 命名常量 + 单位注释 | 测试向量 |
| `usart.c` | ~300 | 三路 init/MSP/callback 混在一起 | 按 UART 分段、callback 分组；不改行为 | 三路回环 |
| `main.c` | 242 | 测试/业务混入 | P0 移入 Selftest + App/Board | 心跳/任务 |
| `gpio.c` | 74 | 反向依赖 mission.h | board 回调注册 | 按键 |

> 不要求每个文件都“变短”；要求逻辑更直、重复更少、单位更清楚。行数不设目标。

### 3.4 内容级 vs 思路级（判定）
- **内容级**：同一算法/协议/调度下的重排、去重、命名、注释、表化、状态收敛、错误路径统一。
- **思路级**：换算法/数据结构/调度/协议实现、跨模块搬代码、改模块边界。
- 内容级默认做；思路级先提案。提案模板：动机 / 影响面 / 风险 / 验收 / 默认不做。

### 3.5 整改报告模板
每个模块子计划完成后按 2.1 的表提交；关键模块附“函数清单：旧 → 新（职责）”，方便你审。

### 3.6 行为等价证据
- 协议类：回环帧、ZDT 电机读写/多机、HC05 帧、陀螺帧；
- 时序类：示波器 50 Hz/50 ms、脉宽；
- 显示类：整屏图/文字；
- 任务类：固定输入/FAKE_IO 的完成/超时路径；
- 记录“测试项—期望—实测”。

---

## 4. 迁移架构（先定，避免边走边改）

### 4.1 工程基座
- **默认**：原地在 `D:\STM32CubeIDE\STM32H723-550MHZ-run` 迁移；P0.1 先整目录备份 + F407 哈希快照。
- **备选**：复制成 `STM32H723-chassis-run`（保留纯测试工程）；需改工程名/.ioc/CMake/.vscode，多一次配置风险。
- Gate 0 决定。

### 4.2 目录与构建
```text
STM32H723-550MHZ-run/
  Core/{Inc,Src}         CubeMX 文件 + 手写 usart.c/spi.c/dma.c
  BSP/{Board,Servo,OLED,LCD,HC05,Gyro,Selftest}
  App/{app.c/h,Actuator,BT,CtrlTick,Mecanum,Mission,Nav,ZDT}
  docs/                  MASTER_PLAN, MIGRATION_LOG, PERIPHERALS, CODE_REVIEW_CHECKLIST
  project/               CMake、linker、startup、预设
```
- 用户模块加在顶层 `project/CMakeLists.txt` 用户区（CubeMX 重生成不丢）。
- `stm32h7xx_hal_conf.h` 当前关掉 UART/SPI/TIM，需要打开；补 `stm32h7xx_hal_uart.c/uart_ex.c/spi.c` 源文件（Gate 0 定放生成列表还是用户区）。
- 迁移期间不重新生成 CubeMX 外设代码；`.ioc` 只保留已验证的 RCC/SYS；P12 再决定是否补齐（可选）。

### 4.3 外设初始化方式
手写移植 F407 的 `usart.c`/`spi.c`/`dma.c` 到 H7 HAL（保留结构，只改 H7 差异：DMAMUX/Request、AF、时钟、HAL 字段），不重新用 CubeMX 生成。代价是 `.ioc` 仍不是外设单一源，登记在文档里。

### 4.4 main / Board / App / Selftest
- `main.c`：`MPU_Config(); HAL_Init(); SystemClock_Config();`（CubeMX 骨架）+ `Board_Init(); App_Init(); while(1){ App_Loop(); }`。
- `Board_Init()`：时钟/GPIO/DMA/UART/SPI、心跳、按键 EXTI、Servo PWM（只回中位）。
- `App_Init()`：HC05/陀螺/ZDT/CtrlTick/LCD/OLED/Mission/Actuator 初始化；测试动作只在 Selftest 宏内。
- `App_Loop()`：`HC05_Poll` → `BT_Parse_Task` → `Mission_CommPoll` → `Mission_Step`；不写舵机、不塞测试。

### 4.5 引脚表（扩展板 V2.0，2026-11-19 修订；旧“镜像 F407”表作废）

依据 `D:\硬件资料\ProPrj_STM32H723ZGT6加拓展版V2.0_copy1_2026-11-15.epro2`（已确认）。扩展板连接器（详见 `docs/PERIPHERALS.md`）：
- CN2/3/6/7 底盘电机 4×XH2.54-4P：12V/GND/PD5/PD6（USART2）
- CN4 视觉 XH2.54-4P：5V/GND/PB10/PB11（USART3；视觉主用，F407 无驱动，预留）
- CN5 陀螺 XH2.54-4P：5V/GND/PE7/PE8（UART7）
- CN8/9 结构电机 2×XH2.54-4P：12V/GND/PC10/PC11（UART4，可选）
- CN1 SPI 屏 2×13 IDC：5V/GND/PB7/PB8/PB9/PB12/PB13/PB14/PB15（SPI2）
- U1/U2/U3 舵机 3×XH2.54-3P：8.4V/GND/PC6、PC8、PC7（TIM3 CH1/CH3/CH2）
- U4/U5/U6 电源：12V/5V/8.4V
- H1–H8 GPIO 扩展/对插排针

| 功能 | 引脚 | 外设/AF | 备注 |
|---|---|---|---|
| 调试串口 | PA9/PA10 | USART1 AF7 | H4/H8；115200；USB-TTL |
| HC05 | PG14/PG9 | USART6 AF7 | H1/H5；DMA1 S5/S6 |
| 视觉（预留） | PB10/PB11 | USART3 AF7 | CN4；F407 无驱动，本次不实现 |
| 陀螺 | PE8/PE7 | UART7 AF7 | CN5；IT 收 |
| 底盘电机 ZDT | PD5/PD6 | USART2 AF7 | CN2/3/6/7；DMA1 S1/S3 |
| 结构电机（可选） | PC10/PC11 | UART4 AF8 | CN8/9；本次默认不做 |
| 舵机 1/2/3 | PC6/PC8/PC7 | TIM3 CH1/CH3/CH2 AF2 | U1–U3；8.4V |
| SPI 屏 | PB13/PB15/PB14 | SPI2 AF5 | CN1；约 2.15 MHz |
| LCD 控制 | PB12/PB8/PB9/PB7 | GPIO | 默认 CS/DC/RST/LED，按排线确认 |
| OLED（做但不使用） | PF0/PF1 | GPIO 软件 I2C | `BOARD_OLED_ENABLE=0`；代码保留 |
| 一键启动 | PA0 | EXTI0 下降沿，上拉 | H2/H6 |
| 心跳 LED | PB2 | GPIO | H3/H7 |
| SWD | PA13/PA14 | — | 调试器占用 |
| HSE | PH0/PH1 | — | 25 MHz；LSE 不用 |
| 电源 | 12V/8.4V/5V/3.3V | — | 共地；电机/舵机独立 |

> 执行时 UART/SPI/定时器映射以本表和 `docs/PERIPHERALS.md` 为准；§6 子计划里的旧引脚名（若还有）按本节覆盖。

### 4.6 时钟/定时器/延时换算

| 项 | F407 | H723（550 MHz） | 备注 |
|---|---|---|---|
| SYSCLK | HSI 16 MHz | HSE 25 MHz → PLL 550 MHz | 已验，不动 |
| HCLK/AXI | 16 MHz | 275 MHz | /2 |
| APB1/2/3/4 | 16 MHz | 137.5 MHz | /2 |
| 定时器时钟 | 16 MHz | 275 MHz | APB×2 |
| TIM6 50 ms | PSC=15999, ARR=49 | PSC=274, ARR=49999 | 1 MHz |
| TIM3 50 Hz | PSC=15, ARR=19999 | PSC=274, ARR=19999 | 1 µs |
| SysTick 1 ms | 16 MHz | 550 MHz（CPU 时钟；SystemCoreClock） | HAL 自动 |
| UART 115200 | 16 MHz | 137.5 MHz（HAL 算 BRR） | 不改 |
| SPI2（屏） | APB2/8=2 MHz | 默认 PLL1Q 275 MHz ÷128 ≈2.15 MHz | P7 用寄存器/示波器确认；SPI1 不再用 |
| OLED I2C | 20 次空循环 @16 MHz | DWT 2–5 µs | 约 100–250 kHz |
| Flash latency | 0 WS | 3 WS | 不动 |
| VOS | 1 | 0 | 不动 |
| CPU_FREQ_BOOST | — | P0.2 实测 0；550 可跑 | 不改选项位 |
| D-Cache | — | 关 | 迁移期间不开 |

### 4.7 DMA/内存/缓存
- **H7 坑**：550 链接脚本把 `.data/.bss` 全放 DTCM（0x20000000），**DTCM 不能被 DMA1/DMA2 访问**。UART DMA 缓冲必须换位置。
- 方案：链接脚本加 `.dma_buf (NOLOAD) : { *(.dma_buf) } >RAM_D2`（0x30000000，32 KB）；缓冲用 `__attribute__((section(".dma_buf")))` 标注。首批：ZDT/USART2 的 `uart1_rx_buf`、HC05/USART6 的 `HC05_DMA_RX_BUF`/`HC05_DMA_TX_BUF`/`HC05_DMA_TX_PENDING`。map 核对 0x3000xxxx。
- H7 DMA：`Init.Request = DMA_REQUEST_USART2_RX/...`（ZDT）、`DMA_REQUEST_USART6_RX/...`（HC05）；`MX_DMA_Init` 开 DMA1 时钟 + NVIC；FIFO/burst 字段显式填安全值。
- **LCD 不做 SPI DMA**（F407 也没真正用）；不搬 DMA2/SPI DMA 初始化和 IRQ。
- D-Cache 保持关闭；以后要开单独评审 MPU/non-cacheable。

### 4.8 中断/回调归属

| 中断/回调 | 归属 | 说明 |
|---|---|---|
| SysTick | `stm32h7xx_it.c`（生成） | HAL 1 ms |
| USART1/2/6_IRQHandler + UART7_IRQHandler | `stm32h7xx_it.c` | USART1 调试 / USART2 ZDT / USART6 HC05 / UART7 陀螺（USART3 视觉预留） |
| DMA1_Stream1/3/5/6_IRQHandler | `stm32h7xx_it.c` | ZDT（USART2）RX/TX、HC05（USART6）RX/TX |
| EXTI0_IRQHandler | `stm32h7xx_it.c` | PA0 |
| TIM6_DAC_IRQHandler | `ctrl_tick.c`（自包含） | 50 ms 置位 |
| `HAL_UART_RxCpltCallback` | `GyroUART.c` | 陀螺 UART7 逐字节 |
| `HAL_UARTEx_RxEventCallback` / `ErrorCallback` / `TxCpltCallback` | `usart.c` | ZDT（USART2）IDLE / 错误重启 / HC05（USART6）续发 |
| `HAL_TIM_PWM_MspInit` | `servo.c` | TIM3 |
| `HAL_SPI_MspInit` | `spi.c` | SPI2 |
| `HAL_GPIO_EXTI_Callback` | `board.c` | 转 App 注册回调，不 include App |

### 4.9 安全保护保留清单
电机速度/方向限幅、舵机 500–2500 µs 限幅、ZDT 环形缓冲边界、通信校验和、超时通道、UART 错误恢复、数组下标检查。整改时逐项核对。

### 4.10 文档
- `docs/H723_MIGRATION_MASTER_PLAN.md`：本计划（含 2.1 整改要求、3.2 样板）。
- `docs/CODE_REVIEW_CHECKLIST.md`：第 3.1 检查表（一页，便于每模块对照）。
- `docs/H723_MIGRATION_LOG.md`：每子计划的目标/整改清单/证据/结论。
- `docs/PERIPHERALS.md`：H723 引脚/时钟/DMA/IRQ/供电。
- `H723_PORT_AI_HANDOFF.md`：P0.1 写入 2.1 整改要求、5.8 可读性、1.5 新顺序；P0.2/P12 更新状态。

---

## 5. 大计划总表（串口/ZDT 提前）

| 阶段 | 子计划 | 内容 | 依赖 | 验收 |
|---|---|---|---|---|
| P0 基线/准备 | P0.1 | 备份、F407 哈希快照、基座、目录、文档落盘（含整改要求） | — | 可还原；文件写清要求 |
| | P0.2 | 550 选项位/时钟只读记录 | P0.1 | CPU_FREQ_BOOST/RDP/BOOT 记录 |
| | P0.3 | 引脚/供电/硬件审计 + `board_pins.h` | P0.1 | 你确认引脚/供电 |
| | P0.4 | main/Board/App/Selftest 骨架；HAL 开关；构建烧录 | P0.3 | PB2 心跳；main 干净 |
| | P0.5 | DMA 安全内存 + DWT 微秒 + 缓存策略 | P0.4 | `.dma_buf` D2；延时准确 |
| | P0.6 | 构建/烧录/调试流程复核 | P0.4 | 一条命令复现 |
| P1 串口（提前） | P1.1 | 调试串口 USART1 PA9/PA10 + 1 ms 时基 | P0 | USB-TTL 打印；1000 tick/s |
| | P1.2 | USART2 ZDT 物理层（PD5/PD6，DMA+IDLE） | P1.1 | 回环帧/IDLE 正确 |
| | P1.3 | UART7 陀螺物理层（PE7/PE8，IT） | P1.1 | 回环/帧正确 |
| | P1.4 | USART6 HC05 物理层（PG14/PG9，DMA） | P1.1 | 1 KB 回环；DMA 地址正确 |
| P2 ZDT 指令（提前） | P2.1 | ZDT 基线移植 + 总线测试（行为基线） | P1.2 | 单机/多机读写正确 |
| | P2.2 | `zdt_protocol` 内容整改 + 重测 | P2.1 | 帧/IDLE/超时不变 |
| | P2.3 | `zdt_cmd` 内容整改 + 重测 | P2.2 | 命令读写/多机不变 |
| | P2.4 | `zdt_angle_poll` + 总线测试 + 多机 + 文档 | P2.3 | 4 电机角度/速度稳定 |
| P3 控制节拍 | P3.1 | TIM6 50 ms | P2 | 50 ms ±1% |
| P4 舵机 | P4.1 | TIM3 三路 50 Hz（PC6/PC8/PC7） | P3 | 3 通道、0.5–2.5 ms |
| P5 按键 | P5.1 | PA0 EXTI + 回调解耦 | P4 | 一次按下一次通知 |
| P6 OLED | P6.1 | 软件 I2C（PF0/PF1，可选）+ DWT 延时 + 内容整改 | P1 | 显示正确；SCL 合理 |
| P7 LCD | P7.1 | SPI2 4.0" 屏（CN1）+ 内容整改 | P1 | 480×320 正确；供电稳 |
| P8 蓝牙 | P8.1 | HC05/BT 协议（USART6）+ 内容整改 | P1.4 | `<...>` 帧/浮点正确 |
| P9 陀螺 | P9.1 | 陀螺帧/校准（UART7）+ 内容整改 | P1.3 | yaw 稳定；无错误 |
| P10 运动 | P10.1 | Mecanum/Actuator + 内容整改 | P4/P2 | 测试向量/方向/限幅 |
| P11 任务 | P11.1 | Mission 状态机/超时 + 内容整改 | P5/P8/P9/P10 | 固定输入完成；超时路径 |
| | P11.2 | Nav 可见性图/几何 + 内容整改 | P11.1 | 固定地图/路径 |
| P12 整机 | P12.1 | 全功能联调/30 min/收尾 | 全部 | 通过；文档/备份完成 |

---

## 6. 子计划（执行前逐个提交审批）

### P0.1 备份 / 基座 / 文档落盘
- **目标**：可回滚起点；把你这次的要求写进文件。
- **改动**：整目录备份；F407 源码树哈希清单（排除 build）+ zip 快照；建 BSP/App/docs 目录；写 `docs/H723_MIGRATION_MASTER_PLAN.md`（含第 2/3 节）、`docs/CODE_REVIEW_CHECKLIST.md`；更新 `H723_PORT_AI_HANDOFF.md`：§2 加“代码内容整改要求”、§5 加 5.8、§6 加“串口/ZDT 提前”。
- **验收**：备份可解压；哈希清单；三份文件写清要求；F407 未改。
- **回滚**：解压备份。

### P0.2 550 基线只读记录
- 只读：OpenOCD `stm32h7x option_read 0 0x1C/0x70` + `mdw` 读 `FLASH_OPTSR_CUR/OPTSR2_CUR/FLASH_ACR`；记录 RDP/CPU_FREQ_BOOST/BOOT0/HSE/PLL/HCLK/APB/`FLASH_LATENCY_3`；更新交接文档 §3.2/§10。已实测：RDP=0xAA、CPU_FREQ_BOOST=0、ACR=0x33。
- 验收：记录表；无写入选项位。

### P0.3 引脚 / 供电 / 硬件审计
- `board_pins.h`（H723 + 扩展板 V2.0）+ `docs/PERIPHERALS.md`；依据 `D:\硬件资料\ProPrj_STM32H723ZGT6加拓展版V2.0_copy1_2026-11-15.epro2`（2026-11-15，已确认）。
- 扩展板连接器：CN1 SPI 屏（2×13 IDC，SPI2）、CN2/3/6/7 底盘电机（USART2 PD5/PD6）、CN4 视觉（USART3 PB10/PB11，预留）、CN5 陀螺（UART7 PE7/PE8）、CN8/9 结构电机（UART4 PC10/PC11，本次不做）、U1–U3 舵机（PC6/PC8/PC7，8.4V）、U4–U6 电源（12V/5V/8.4V）、H1–H8 GPIO 扩展。
- 调试：SWD PA13/PA14；**调试 = USART1 PA9/PA10；HC05 = USART6 PG14/PG9**；视觉 USART3 预留。
- 验收：CN1 默认已确认；CN4 视觉；OLED 做但不使用；结构电机暂不做；8.4V 由你处理——P0.3 可关闭。

### P0.4 骨架 / main / CMake / HAL 开关
- 新建 `BSP/Board/board.c/h`、`App/app.c/h`、`BSP/Selftest/selftest.c/h`；`main.c` 改为 CubeMX 骨架 + `Board_Init/App_Init/App_Loop`；小灯移到 Selftest（PB2 心跳）；顶层 `project/CMakeLists.txt` 加用户源/头；打开 `HAL_UART/SPI/TIM`；补 `uart.c/uart_ex.c/spi.c` 源。
- 验收：clean build；烧录 verify；PB2 心跳；main 无业务/测试；F407 未改。

### P0.5 DMA 安全内存 / DWT 微秒 / 缓存策略
- 链接脚本加 `.dma_buf` 到 RAM_D2；`BSP/Board/bsp_delay.c/h`（DWT，`BSP_DelayUs`）；确认无 `SCB_EnableDCache/ICache`；PB2/示波器测 1000 µs。
- 验收：map 地址 0x3000xxxx；延时 ±1%；D-Cache 关；记录。

### P0.6 构建 / 烧录 / 调试流程复核
- 核对 `.vscode/tasks.json`、`settings.json`（当前 cmsis-dap/WCH-Link）、预设、OpenOCD target/interface、ELF 路径；把命令写进迁移日志。
- 验收：一条命令构建；一条命令烧录；verify OK。

### P1.1 调试串口 + 1 ms 时基
- 新增 `Core/Src/usart.c/h`（先调试 UART）+ `BSP/Debug/dbg.c/h`；**USART1 PA9/PA10 AF7，115200**（H4/H8 排针）；`DBG_Print/DBG_Printf`。
- 1 ms：每秒打印 `HAL_GetTick` 增量；DWT 复核。
- **整改**：`usart.c` 按 UART 分段；DBG 模块只做“初始化/发送”，不套多余层。
- 验收：USB-TTL 无乱码；1000 tick/s ±5%。

### P1.2 USART2 ZDT 物理层
- `huart2` + PD5/PD6 AF7 + DMA1 Stream1/3（`DMA_REQUEST_USART2_RX/TX`）；`HAL_UARTEx_ReceiveToIdle_DMA`；`UART1_*` 包装 + 回调；`uart1_rx_buf` 放 `.dma_buf`；`dma.c` NVIC；`it.c` 加 handler。
- **先审（A17）**：`usart.c`/DMA 回调是大段移植；先提交简化后的函数清单 + 关键代码（init/MSP/DMA/回调）给你看，确认“确实简单了”后再写入。
- **整改**：`usart.c` 里 ZDT 的 RX/TX/错误回调集中成一段；先不改协议层。
- 验收：CN2/3/6/7 任一电机 + USB-TTL 已知帧收发；IDLE 触发；1000 帧无丢。

### P1.3 UART7 陀螺物理层
- `huart7` PE7/PE8 AF7，IT 收；`it.c` UART7 handler；移植 `GyroUART.c/h`（句柄改 `huart7`，先跑通，P9 再整改解码）。
- **先审（A17）**：先给简化后的逐字节收包/校验/解码结构，确认后再写。
- 验收：TX-RX 回环或 USB-TTL 发 0x5A 帧，能收/解析；无 ORE。

### P1.4 USART6 HC05 DMA 物理层
- `huart6` PG14/PG9 AF7 + DMA1 Stream5/6（`DMA_REQUEST_USART6_RX/TX`）；circular RX/normal TX；`HC05.c/h`（句柄改 `huart6`）；`HC05_DMA_*` 放 `.dma_buf`。
- **先审（A17）**：先给简化后的 DMA/环形缓冲/回调结构，确认后再写。
- **整改**：暂不动 HC05 内部；先跑通（P8 整改 TX 状态）。
- 验收：H1/H5 1 KB 回环；map 地址正确；无 DMA 错误。

### P2.1 ZDT 基线移植 + 总线测试
- 移植 `zdt_protocol.c/h`、`zdt_cmd.c/h`、`zdt_angle_poll.c/h`、`zdt_bus_test.c/h`；**句柄 `huart2`（USART2 PD5/PD6，CN2/3/6/7），DMA1 S1/S3，请求 USART2**；只做 H7 最小适配；记录行为基线（命令/应答/时序/多机）。
- **先审（A17）**：ZDT 是 ~1600 行的大模块；先给“保留/裁剪清单 + 关键接口 + 简化后的主流程”，确认后再写；不得整包复制。
- 验收：单机 Enable/Vel/Pos/Stop/Sync、读速度/位置/状态；多机寻址；总线测试；4 个 CN 口至少 1 个电机实测。
- **说明**：这一步的代码不是最终版；P2.2/P2.3 交付可读版。

### P2.2 `zdt_protocol` 内容整改
- 收敛收包路径：字节环/帧队列/wait 三套 → 一条明确流程；去重复状态；保留 API 与协议。
- **先给你看简化后的函数清单/关键代码/差异**（A15/A17），确认“确实简单了”后再改；改完重跑 P2.1 全部测试。
- 验收：帧/IDLE/超时/多机行为不变；报告整改清单。

### P2.3 `zdt_cmd` 内容整改
- 统一组帧/发送/读应答的重复代码；读命令用 typed helper/表；保留全部公开 API；分组（系统/运动/回零/读取/参数）。
- **先给你看简化后的函数清单/关键代码/差异**；确认后再改，改完重跑 P2.1 测试。
- 验收：命令/多机/超时行为不变；报告整改清单。

### P2.4 `zdt_angle_poll` + 总线/多机 + 文档
- 整理 `zdt_angle_poll.c`（轮询顺序、地址表、超时）；完善 `zdt_bus_test`；4 电机角度/速度验证；写 ZDT 文档（命令表/地址/时序）。
- 验收：4 电机稳定；无丢帧；文档齐。

### P3.1 TIM6 50 ms
- 移植 `ctrl_tick.c/h`；`PSC=274, ARR=49999`；`TIM6_DAC_IRQHandler` 自包含；保留 `s_due` 语义。
- **整改**：常量命名/注释；不加 wrapper。
- 验收：50 ms ±1%（打印/示波器/SWD）。

### P4.1 TIM3 三路 50 Hz 舵机
- 移植 `servo.c/h`；`PSC=274, ARR=19999`；**PC6=CH1 / PC8=CH3 / PC7=CH2**；删 F407 的 90→30→60；`Servo_Init` 只回中位；测试放 Selftest 宏。
- **供电 8.4V**（U1–U3）；确认舵机额定电压，必要时降压。
- **整改**：角度→脉宽函数保留限幅；去重；单位注释。
- 验收：示波器 3 通道、50 Hz、0.5–2.5 ms、无抖动；舵机独立供电。

### P5.1 PA0 EXTI + 回调解耦
- `board.c` 配 PA0 下降沿/上拉/NVIC；`HAL_GPIO_EXTI_Callback` 调注册的 App 回调；`it.c` 加 `EXTI0_IRQHandler`；App 注册 `Mission_StartBtn_Notify`。
- 验收：一次按下一次通知（必要时加最小去抖）；无 BSP→App include。

### P6.1 OLED
- 移植 `OLED.c/h`、`OLED_Font.h`；**PF0/PF1 开漏；`BOARD_OLED_ENABLE=0`，做但不使用，App_Init 不调用**；`I2C_Delay` 改 DWT 微秒；`LCD_MIRROR_OLED=0`；OLED.c 的 RCC 使能改 GPIOF。
- **整改**：I2C start/stop/write helper；字符 8 字节循环去重；保留协议/字库。
- 验收：文字正确；SCL 100–250 kHz；10 min 稳定。

### P7.1 4.0" LCD
- 移植 `lcd.c/h`、`lcd_font.c/h`；`spi.c/h` 改 **SPI2 PB13/PB15/PB14**（Mode 0，软件 NSS，分频 128，H7 的 `NSSPMode/FifoThreshold/MasterKeepIOState/IOSwap` 显式初始化）；控制脚 **PB12/PB8/PB9/PB7（CN1，按排线确认）**；不搬 SPI DMA；自检放 Selftest 宏。
- **整改**：行发送/填充 helper；颜色常量；去重复循环；保留字库。
- 验收：方向/颜色正确；无条纹；init 时间接近 F407；3.3V 电流/压降正常（背光外部供电）。

### P8.1 HC05 / BT 协议
- 移植 `HC05.c/h`、`bt_parse.c/h`；**句柄 `huart6`（USART6 PG14/PG9，H1/H5；CN4 USART3 留给视觉）**；`App_Loop` 接 `HC05_Poll/BT_Parse_Task`。
- **整改**：TX busy/pending 状态收敛；环形 RX 读写更直；帧解析短。
- **风险**：`sscanf("%f,...")` 在 newlib-nano 下可能没浮点 scanf；先实测，若坏，Gate 0 决定 `-u _scanf_float` 或小解析器。
- 验收：`<...>` 帧、查询响应、浮点正确。

### P9.1 陀螺
- 在 P1.3 驱动基础上整理；**句柄 `huart7`（UART7 PE7/PE8，CN5）**；**整改**：4 段重复校验/case → `gyro_validate_frame()` + 一个 decode switch；校准命令/单位注释；保留协议。
- 验收：10 min 帧有效；yaw 稳定；与 F407/模块显示一致。

### P10.1 Mecanum / Actuator
- 移植 `mecanum.c/h`、`actuator.c/h`；`CtrlTick` 接入；保留 3000 rpm 限幅/方向。
- **整改**：3000/60/2π 等魔法数命名；`wheel_to_dir_rpm` 单位注释；`Actuator_*` 状态更直。
- 验收：固定测试向量输出正确；方向/限幅；无 HAL 错误。

### P11.1 Mission
- 移植 `mission.c/h`、`mission_motion`、`waypoints`、`taskcode`；`Mission_Init/Step/CommPoll` 进 App；EXTI 通知；陀螺 yaw；不动状态语义/任务参数。
- **整改**：长 switch/重复 `TimeoutAct/Start` → 每状态短 helper/表；单位/常量；`mission_waypoints` 已是样板。
- **先给你看函数清单/目标结构**。
- 验收：固定输入/FAKE_IO 任务完成；超时/故障路径；与 F407 差异记录。

### P11.2 Nav
- 移植 `nav.c/h`、`nav_global`、`nav_slip`、`nav_cfg`；不动算法/地图数据。
- **整改**：几何/可见性重复 → helper；单位/常量；路径输出更直。
- 验收：固定地图/路径与 F407 一致；边界/障碍用例。

### P12.1 整机验收 / 收尾
- 全功能联调；30 min 连续任务；电源/温升；关闭测试宏；更新 4 份文档；可选 `.ioc` 同步（单独评审）；最终全量备份。
- 验收：1.2 全部满足；你验收。

---

## 7. 每阶段所需硬件

| 阶段 | 需要 |
|---|---|
| P0 | H723 核心板 + 扩展板 V2.0、ST-LINK/WCH-Link、万用表、电源 |
| P1 | USB-TTL（USART1 PA9/PA10）；ZDT 电机/驱动器（CN2/3/6/7，P1.2 可先回环） |
| P2 | ZDT 电机/驱动器（单机+多机）；USB-TTL |
| P3/P4 | 示波器/逻辑分析仪；舵机 + 8.4V 电源 |
| P5 | 按键模块 |
| P6 | 0.96" OLED（可选，PF0/PF1） |
| P7 | 4.0" LCD + CN1 排线 + 5V 供电 + 万用表 |
| P8 | HC05 + 手机/蓝牙终端（USART6 PG14/PG9） |
| P9 | 陀螺模块（CN5） |
| P10–P12 | 完整底盘/场地、全部模块、稳定电源 |

缺模块时可用回环做“驱动级验收”，但整机验收必须有真模块；是否允许由你 Gate 决定。

---

## 8. 风险与缓解

| # | 风险 | 影响 | 缓解 |
|---|---|---|---|
| 1 | 内容整改引入行为回归 | 功能坏 | 先基线后改；逐命令/逐状态测试；改后重测 |
| 2 | 整改范围失控/顺手改 | 不可审 | 一个子计划一个模块；整改清单；A7/A13 |
| 3 | 思路级改动风险 | 行为/协议变 | 单独提案；默认不做 |
| 4 | ZDT 大模块（~1600 行）整改 | 时间长/回归 | 分 P2.1–P2.4；先跑通后改；先看函数清单 |
| 5 | F407 工作区 dirty（只有旧提交） | 误用 HEAD/误清理 | 用当前工作区；哈希快照；不做 git 操作 |
| 6 | DTCM 不能被 DMA 访问 | DMA 静默失败 | `.dma_buf` 放 RAM_D2；P1.2 先回环验证 |
| 7 | DMAMUX Request 配错 | 串口不通 | 用 H7 `DMA_REQUEST_*` 宏；逐路回环 |
| 8 | SPI2 内核时钟不是 APB2 | LCD 花屏 | 读寄存器确认；分频 128；示波器测 PB13 SCK |
| 9 | 定时器仍按 16 MHz 算 | 50 Hz/50 ms 错 | 全部按 275 MHz 重算；示波器 |
| 10 | OLED 延时按 16 MHz 写 | OLED 不亮 | DWT 微秒；测 SCL |
| 11 | 核心板 3.3V 电流不足 | 掉压/复位 | 量电流；扩展板 5V/12V/8.4V 外部供电；共地 |
| 12 | CN1 控制脚顺序未确认 | LCD 不亮/花屏 | 按 CN1 丝印/排线确认；只改 board_pins.h 宏 |
| 13 | `sscanf %f` nano 不可用 | HC05 浮点解析失败 | P8 实测；单独批修复 |
| 14 | CubeMX 重生成冲掉手写代码 | 丢配置 | 不重生成；用户源放顶层 CMake；登记 |
| 15 | 电源/地噪声 | 舵机/电机导致复位 | 独立供电、共地、去耦；先电源后软件 |
| 16 | 中文 JSON/编码 | 配置损坏 | UTF-8 写后回读校验 |
| 17 | 扩展板引脚与 F407 不同（UART/SPI/舵机全变） | 照搬 F407 代码会接错 | 以 §4.5/PERIPHERALS 为准；P1 每口回环/实测 |
| 18 | CPU_FREQ_BOOST=0（实测）但 550 可跑 | 超出 ST 规格/长期稳定性未知 | 不写选项位；30 min 烤机；异常时使能 boost 或降 520 |

---

## 9. Gate 0：需要你拍板/确认的事

1. **代码内容整改的范围/标准**（第 2.1/3 节）：架构/API/文件划分冻结，内容级默认改，思路级先提案；`mission_waypoints.c` 为样板——确认。
2. **串口/ZDT 提前**：按 1.5 顺序；调试 USART1 PA9/PA10；HC05 USART6 PG14/PG9；视觉 USART3 预留；HC05/陀螺协议默认留 P8/P9。
3. **工程基座**：原地 550 工程（推荐，先备份）还是复制新工程？
4. **调试串口**：USART1 PA9/PA10（H4/H8；PA13/PA14 是 SWD）；HC05 用 USART6 PG14/PG9——确认。
5. **扩展板 V2.0**：CN1 默认已确认；CN4 视觉（USART3 预留）；OLED 做但不使用；结构电机暂不做；8.4V/电源由你处理——确认。
6. **ZDT 硬件**：P2 需要 ZDT 电机/驱动器（CN2/3/6/7，单机+多机）；现在可用吗？不能则 P2 只做协议级，不算完全通过。
7. **550 选项位**：P0.2 已读：RDP=0xAA，CPU_FREQ_BOOST=0，FLASH_ACR=0x33；550 实测可跑；未写选项位。若后续不稳定，再决定使能 boost 或降 520。
8. **HAL 源文件**：`uart/uart_ex/spi` 加在生成的 `project/cmake/stm32cubemx/CMakeLists.txt`（CubeMX 重生成会丢）还是顶层用户区？
9. **ZDT 整改方式**：P2.1 先基线再整改（推荐，稳），还是直接看方案写干净版再测？
10. **F407 参考**：当前工作区有未提交修改，作为行为参考；确认不做 git 清理/提交。
11. **`sscanf %f`**：若 F407 上也不工作，是否允许迁移中做最小修复（linker `-u _scanf_float` 或小解析器）？
12. 确认“550HZ”按 **550 MHz** 理解。

---

## 10. 审批与执行流程

1. 你批准本总计划 → P0.1 把计划、检查表、整改要求写进 `docs/` 和 `H723_PORT_AI_HANDOFF.md`。
2. 我提交 **P0.1 子计划**（目标/改动/验收/回滚）→ 你批准 → 执行 → 证据 → 你确认。
3. 依次 P0.2 … P12.1；每个子计划独立审批；大模块（ZDT/Mission/Nav/LCD）先交“函数清单/目标结构”。
4. 每个子计划汇报固定包含：改动文件、整改清单、行为证据、风险、下一步、第 2 节自检。
5. 遇到硬件缺失/未知现象：停下记录，不猜、不掩盖；由你决定继续/换方案。
6. 全部完成后交付：可运行工程、4 份文档、整改记录、验收证据、最终备份。
