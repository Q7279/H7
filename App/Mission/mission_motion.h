/**
 * @file mission_motion.h
 * @brief 超时（三函数）+ 底盘运动忙闲（GOTO / NUDGE / HOLD）
 *
 * 超时：
 *   Start — 开通道、打时间戳，获得 Poll 资格
 *   Poll  — 主循环轮询所有已开通道，超时只置专属 flag，不提前退出
 *   Act   — RESET 刷新时间戳，或 STOP 取消轮询
 * 运动：
 *   MISSION_USE_NAV=1：GotoAbs → Nav_SetGoal（不写 s_body）；Poll≈50ms
 *     SpinOnce → WheelVel；到位 Nav_IsArrived → OnDone（不 += s_body）
 *   MISSION_USE_NAV=0 或 Nudge：s_body 差分 → Mec_Inv → WheelGoto，OnDone 累加 x/y
 *   yaw：OnDone / Poll 用陀螺仪刷新，不累加指令转角
 */
#ifndef MISSION_MOTION_H
#define MISSION_MOTION_H

#include <stdint.h>

#include "mecanum.h"
#include "mission_waypoints.h"

/** 超时通道（各有独立 armed / t0 / limit / flag） */
typedef enum {
  TO_GOTO = 0, /* 开环走点；到期 flag → FAULT_GOTO_TIMEOUT */
  TO_ALIGN,    /* 对准 / 等码；到期 flag → FAULT_ALIGN_TIMEOUT */
  TO_ARM,      /* 夹爪等待；到期 flag → FAULT_ARM_TIMEOUT */
  TO_NO_MOVE,  /* 无有效推进；到期 flag → FAULT_NO_MOVE */
  TO_COUNT
} mission_timeout_id_t;

/** Act 动作：刷新计时 或 关掉通道 */
typedef enum {
  TO_ACT_RESET = 0, /* 刷新 t0，仍参与 Poll；清 flag */
  TO_ACT_STOP       /* armed=0，不再 Poll；清 flag */
} mission_timeout_act_t;

/** 故障原因 g_fault（OLED「FAULT n」中的 n） */
typedef enum {
  FAULT_NONE = 0,
  FAULT_GOTO_TIMEOUT,  /* 1 走点超时 */
  FAULT_ALIGN_TIMEOUT, /* 2 对准超时或次数用尽 */
  FAULT_ARM_TIMEOUT,   /* 3 夹爪超时 */
  FAULT_NO_MOVE,       /* 4 无移动 */
  FAULT_BAD_WAYPOINT,  /* 5 目标点无效 */
  FAULT_OTHER,         /* 6 其它 */
  FAULT_ESTOP          /* 7 急停（串口 x / 以后的按钮） */
} mission_fault_t;

/** 底盘当前运动模式 */
typedef enum {
  MOTION_IDLE = 0,
  MOTION_GOTO,
  MOTION_NUDGE
} motion_mode_t;

/* ---- 超时三函数 ---- */
/** 清零全部通道（Init 时调用） */
void Mission_TimeoutClearAll(void);
/** 开通道：记时间戳与时限，清 flag，开始参与 Poll */
void Mission_TimeoutStart(mission_timeout_id_t id, uint32_t limit_ms);
/** 主循环调用：轮询所有 armed 通道，超时置对应 flag，不提前退出 */
void Mission_TimeoutPoll(void);
/** RESET=刷新时间戳；STOP=取消轮询；都会清该路 flag */
void Mission_TimeoutAct(mission_timeout_id_t id, mission_timeout_act_t act);
/** 读专属超时标志（读不清零） */
uint8_t Mission_TimeoutFlag(mission_timeout_id_t id);

/*
 * ---- 运动忙闲 ----
 * GotoAbs / Nudge：x/y 仍按「目标−里程计」或视觉偏差进 Mec_Inv（与原先一致）。
 * yaw：OnDone / Poll 用陀螺仪刷新，不再指令累加。
 */
void Mission_MotionInit(mec_t *geom);   /**< 绑麦轮几何；清超时+清零里程计 */
void Mission_MotionHold(void);         /**< 强制空闲（清 busy）+ Actuator_WheelHold */
void Mission_MotionOnDone(void);       /**< 到位：累加 x/y；STOP TO_GOTO；清 busy；喂狗 */
uint8_t Mission_MotionBusy(void);      /**< 1=底盘还在走（GOTO/NUDGE 未完成） */
motion_mode_t Mission_MotionMode(void); /**< 当前 MOTION_IDLE / GOTO / NUDGE */

/** 开环或 Nav 走到绝对位姿。0=已启动，1=目标无效。USE_NAV 时内部 Nav_SetGoal */
uint8_t Mission_MotionGotoAbs(const mission_pose_t *tgt);
/** 相对微调一步（视觉偏差×增益限幅）→ Mec_Inv，启动 NUDGE（不走 Nav） */
void Mission_MotionNudge(float dx, float dy, float dyaw);
/**
 * 主循环：刷新陀螺仪航向。
 * Nav-GOTO：节拍调用 SpinOnce+WheelVel，IsArrived→OnDone；
 * 否则：WheelIsDone→OnDone。
 */
void Mission_MotionPoll(void);

/*
 * ---- 里程计 ----
 * x/y：开环指令累加（与原先相同）。
 * yaw：串口陀螺仪相对发车零偏（弧度），不是 += 指令转角。
 */
const mission_pose_t *Mission_Odom(void); /**< 读当前估计位姿 (x,y,yaw) */
void Mission_OdomReset(void);             /**< 位姿对齐 WP_HOME + 采陀螺仪零偏（发车/Init） */
/** 直接设当前位姿（开环调试用，例如串口 o 命令；不触发规划） */
void Mission_OdomSet(float x, float y, float yaw);

#endif /* MISSION_MOTION_H */
