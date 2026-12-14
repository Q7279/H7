/**
 * @file nav_cfg.h
 * @brief 导航可调参数（2.4 m 十字走廊场地 + 麦轮航向锁定平移）
 *
 * 改场地尺寸 / 速度上限时优先改本文件，避免在 nav_*.c 里写死魔法数。
 * 与 Mission 开关：
 *   MISSION_USE_NAV=1 → ST_GOTO_* 走全局跟踪+摩擦滤波；=0 → 旧 (tgt−odom) 一次 Mec_Inv
 *   ACTUATOR_ZDT_VEL=1 → Actuator_WheelVel 经 ZDT 速度模式发四轮；=0 仅开环积分联调
 *
 * 坐标系与站点表一致：世界系 X/Y 单位 m；车体 X 前、Y 左；导航段默认 omega≈0。
 * 禁区原始矩形写在 nav_global.c 的 s_raw_rects[]（本文件只管膨胀半径等）。
 * 数值与 F407 完全一致（任务参数冻结）；H723 只换平台，不改导航参数。
 */
#ifndef NAV_CFG_H
#define NAV_CFG_H

/** 1=GOTO 使用 Nav（可见性图+摩擦滤波）；0=旧开环差分打满角 */
#ifndef MISSION_USE_NAV
#define MISSION_USE_NAV 1
#endif

/** 1=Actuator 经 00 AA Emm 分速下发四轮；0=不发总线，只靠 Nav 积分位姿联调 */
#ifndef ACTUATOR_ZDT_VEL
#define ACTUATOR_ZDT_VEL 1 /* 临时：开环整场/串口动作测试需要真发总线；测完改回 0 */
#endif

/** 1=空闲时轮询四轮 0x36 位置；0=关闭。
 * 当前没有代码使用 ZDT_AnglePoll_Get，且轮询会和 50 ms 速度帧/调试读命令抢总线
 * （zdt_cmd_raw 会直接返回 ZDT_ERR_BUSY），默认关闭。 */
#ifndef ACTUATOR_ANGLE_POLL
#define ACTUATOR_ANGLE_POLL 0
#endif

/* ---------- 场地 / 可见性图容量 ---------- */
#define NAV_FIELD_M 2.40f     /* 正方形边长 (m)，与赛场图一致（文档用） */
#define NAV_TEMP_OBS_MAX 8    /* 全局临时圆障槽位数 */
#define NAV_VG_NODE_MAX 64    /* S/G + 禁区角 + 临时 AABB 角；Dijkstra 节点上限 */
#define NAV_PATH_MAX 64       /* 输出折线最多点数 */

/* ---------- 碰撞几何 ---------- */
#ifndef NAV_ROBOT_R_M
#define NAV_ROBOT_R_M 0.18f /* 车体膨胀半径 (m)：0.15 车体 + 0.03 定位/控制余量（2026-11-20） */
#endif
/* 车体半径仍是 0.15；0.18 是规划用的“安全半径”，给 3 cm 偏差留余量 */

/* ---------- 全局纵向速度（梯形 v_ref） ---------- */
#define NAV_VMAX_MPS 0.40f    /* 直线段最高参考速率 m/s */
#define NAV_AMAX_MPS2 1.20f   /* 梯形加减速上限 m/s^2 */
#define NAV_SEG_V0_MPS 0.15f  /* 每段起步初速 m/s；折点切换用，避免 0→0 卡死 */
#define NAV_SEG_SWITCH_M 0.02f /* 距非终点折点近于此 (m) 则归下一段起步 */
#define NAV_MU_ETA 0.60f      /* 摩擦余量系数 η∈(0,1) */
#define NAV_MU_G 2.00f        /* 初值 hat(μ)·g (m/s^2)；摩擦圆半径≈η·此项 */

/* ---------- 路径跟踪 / 到位 ---------- */
#define NAV_LOOKAHEAD_M 0.35f /* 前视点沿弧长超前距离 (m) */
#define NAV_ARRIVE_EPS_M 0.04f /* |pose−goal| 小于此 (m) 视为到位 */
#define NAV_ARRIVE_V_EPS 0.05f /* 到位时还要求 |v| 小于此 (m/s) */

/* ---------- 段末参考速 / 爬行速 ---------- */
#define NAV_MIN_VREF_MPS 0.05f /* 段末梯形 vref 低于此且未到目标 → 用爬行速 */
#define NAV_CREEP_MPS 0.15f    /* 爬行速 (m/s)，防段末 vref→0 卡死 */

/* ---------- 控制周期 ---------- */
#define NAV_DWA_DT_S 0.05f    /* 与 Mission_MotionPoll 约 50ms 对齐；名含 DWA 为历史遗留 */

/* ---------- 四轮 ZDT 地址（2026-11-21 按电机标签确认） ----------
 * 1 LF（左前）/ 2 RF（右前）/ 3 LB（左后）/ 4 RB（右后），与 Mec_Inv 轮序一致。
 * 转向/辊子朝向仍需逐轮点动确认（串口命令 j）。 */
#define NAV_ADDR_LF 1U
#define NAV_ADDR_RF 2U
#define NAV_ADDR_LB 3U
#define NAV_ADDR_RB 4U

/* 逐轮方向取反：bit0 LF / bit1 RF / bit2 LB / bit3 RB（0=不取反）。
 * 轮子装反、相线接反时用它软件修正；辊子手性装错不能靠它修（会横移/自转错）。
 *
 * 2026-11-23 实车确认：1(LF)/3(LB) dir=0 为正转，2(RF)/4(RB) 需要 dir=1，
 * 小车才是正 X 前进。所以“右侧取反” = bit1+bit3 = 0x0A。
 * 以后改安装方向只改这一个数：
 *   0x0A = 右侧取反（当前）
 *   0x05 = 左侧取反
 *   0x00 = 四轮都不取反
 *   0x0F = 四轮全取反
 * 运行时也可用串口 k 命令临时改（掉电恢复为本宏）。 */
#ifndef NAV_WHEEL_DIR_INV
#define NAV_WHEEL_DIR_INV 0x0AU
#endif
#define NAV_VEL_ACCEL_RPM_S 500U /* 历史：ZDT_Vel_X 加速度 RPM/S */

/* ---------- Emm 速度加速度档位（0~255）与“再提速”方法 ----------
 * 2026-11-20 A4 实测（12 V 空载，从静止到 ±5%，5 ms 采样）：
 *   accel=10  : 0→95 rpm 1191 ms，0→191 rpm 2367 ms，稳态偏低 2~7%
 *   accel=200 : 0→95 rpm  309 ms，0→191 rpm  561 ms，稳态偏低 1~3.4%
 *   accel=200 约 330 rpm/s，已接近扭矩/电流饱和；255 预计只多 5~10%，风险更大。
 *
 * 想进一步提高响应，按代价从低到高：
 *   1) 提高电机母线电压 12 V→24 V：高速段反电动势余量翻倍，同样电流限幅下
 *      加速和最高转速都会上去（需确认电机额定电压/电流、电源与线径）；
 *   2) 指令平滑：Nav 的 vref/ω 分级或加斜率限制，避免阶跃；轮子不打滑，
 *      实际到位反而更快、里程计更准；
 *   3) 稳态前馈：200 档实测偏低 1~3%，可把下发 rpm 乘 1.01~1.03 补偿
 *      （目前未启用，需带载标定，四轮分别标）；
 *   4) 动态 accel：直线段 200，ALIGN/最后 10 cm 用 100~150，减小冲击和超调；
 *   5) 降低轮端惯量/负载（轮径、联轴器、机械臂配重）。
 *
 * 注意：不要盲目上 255。电流冲击、丢步、轮子打滑、12 V/24 V 跌落都会让
 *       实际表现更差；每次改完用 zdt_speed_test（ZDT_SPEED_TEST=1）复测。 */
#define NAV_VEL_ACCEL_EMM 200U

#endif /* NAV_CFG_H */
