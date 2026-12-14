/**
 * @file mission_cfg.h
 * @brief Mission 可调参数（时限 / 对准阈值 / 几何 / 联调开关）
 *
 * 改场地速度或几何时优先改本文件，避免在状态机里写死魔法数。
 * 动作完成由 Actuator_*IsDone 报告（Nav-GOTO 除外，靠 Nav_IsArrived）。
 * 导航开关/速度/地图栅格在 App/Nav/nav_cfg.h（MISSION_USE_NAV、ACTUATOR_ZDT_VEL）。
 *
 * H723 迁移说明（时限/阈值/几何数值与 F407 完全一致，任务参数冻结）：
 *   MISSION_FAKE_IO     默认 0：PA0 EXTI（P5）/视觉/P8 未就绪前不自动启动；F407 原为 1。
 *   MISSION_USE_DISPLAY 默认 0：OLED（P6）/LCD（P7）未移植，显示调用编译掉。
 */
#ifndef MISSION_CFG_H
#define MISSION_CFG_H

/* ---------- 显示 / 联调开关（H723 平台适配，不动任务参数） ---------- */
#ifndef MISSION_USE_DISPLAY
#define MISSION_USE_DISPLAY 0 /* 1=OLED/LCD 已移植；0=显示调用不编译 */
#endif

/* ---------- 超时上限 (ms)，到期进 ST_FAULT ---------- */
#define MISSION_LIMIT_GOTO_MS 12000U    /* 单次开环走点 */
#define MISSION_LIMIT_ALIGN_MS 8000U    /* 视觉微调 / 等任务码 */
#define MISSION_LIMIT_ARM_MS 8000U      /* 抓取或放置等待 */
#define MISSION_LIMIT_NO_MOVE_MS 12000U /* 无移动看门狗（略小于赛规 15s） */

/* ---------- 视觉对准：偏差小于阈值视为对准成功 ---------- */
#define MISSION_ALIGN_EPS_XY_M 0.01f   /* |dx|,|dy| (m) */
#define MISSION_ALIGN_EPS_YAW_RAD 0.05f /* |dyaw| (rad) */

/* ---------- Nudge：一步纠偏的增益、限幅与最大次数 ---------- */
#define MISSION_NUDGE_GAIN 0.8f         /* 实际下发 = 视觉偏差 * 增益 */
#define MISSION_NUDGE_MAX_XY_M 0.05f    /* 单步最大平移 (m) */
#define MISSION_NUDGE_MAX_YAW_RAD 0.20f /* 单步最大转角 (rad) */
#define MISSION_ALIGN_MAX_RETRY 8U      /* 超过次数 → ALIGN 故障 */

/* ---------- 麦轮几何默认值（务必改成实车测量） ---------- */
#define MISSION_WHEEL_R_M 0.04f /* 轮半径 R (m)：实测轮径 80 mm → R=0.04 */
#define MISSION_LX_M 0.095f     /* 前后半轴距 lx (m)：1-3 中心距 190 mm /2 */
#define MISSION_LY_M 0.121f     /* 左右半轴距 ly (m)：1-2 中心距 242 mm /2 */

/* ---------- 外部姿态（F3-Pose，UART7/CN5） ---------- */
#define MISSION_POSE_MAX_AGE_MS 100U /* 超过此时长视为无姿态，退回 Nav 开环积分 */

/* ---------- 调试：USART1 打状态/故障 ---------- */
#ifndef MISSION_DEBUG
#define MISSION_DEBUG 1 /* 1=状态变化打 [ms] state=…；OLED 不做后靠它看流程 */
#endif

/* ---------- 联调：占位延时 + 伪视觉/任务码（正式接真外设前关掉） ---------- */
#define MISSION_STUB_DELAY_MS 500U /* Actuator/视觉空函数延时，便于观察状态 */
#ifndef MISSION_FAKE_IO
#define MISSION_FAKE_IO 0 /* 1=注入 SetVision(0,0,0) 与伪任务码、假启动；0=等外部输入 */
#endif
#define MISSION_FAKE_TASK_STR "452+321+254+312"

#endif /* MISSION_CFG_H */
