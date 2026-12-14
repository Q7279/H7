/**
 * @file actuator.h
 * @brief 执行器接口（轮系 / 夹爪）；Mission 只经本文件发令与查完成
 *
 * 完成标志 s_act_* 在 actuator.c 唯一定义，本头文件 extern。
 *
 * 轮系两种用法：
 *   WheelGoto  — Nudge/旧开环：下发目标角（现仍为假：立刻 done + 延时）
 *   WheelVel   — Nav GOTO：周期下发车体速度→四轮转速；到位不靠 WheelIsDone，
 *                而靠 Nav_IsArrived。ACTUATOR_ZDT_VEL=0 时不发总线。
 *   WheelHold  — 速度置 0 / 锁停；FAULT 每圈会调，不加长延时
 *
 * ACTUATOR_ZDT_VEL=1：WheelVel 只 stash；Poll 优先 tx_only 发 00 AA，
 * 空闲再 ZDT_AnglePoll_Step。速度不等 ACK。
 */
#ifndef ACTUATOR_H
#define ACTUATOR_H

#include <stdint.h>

#include "main.h"
#include "mecanum.h"
#include "mission_cfg.h"
#include "nav_cfg.h"

/** 轮系上次「位置型」指令是否完成；Nav 速度模式期间可为 0 */
extern uint8_t s_act_wheel_done;
/** 夹爪上次指令是否完成 */
extern uint8_t s_act_arm_done;

/** 下发四轮目标转角 (rad)。联调假：置 done=1 + STUB 延时 */
void Actuator_WheelGoto(const mec_wheel_t *wheel);

/** 四轮速度 0；可选对 ZDT 发 0 速。FAULT 路径调用，勿加长延时 */
void Actuator_WheelHold(void);

/** 1=位置型 Goto/Hold 已完成（Nav 速度段不依赖本标志） */
uint8_t Actuator_WheelIsDone(void);

/**
 * 车体速度 → Mec_InvVel →（可选）00 AA Emm 分速。
 * @param geom 麦轮几何；NULL 则用上次非空指针
 */
void Actuator_WheelVel(const mec_t *geom, float vx, float vy, float omega);

/**
 * 逐轮方向取反掩码：bit0 LF / bit1 RF / bit2 LB / bit3 RB。
 * 左右电机镜像安装时，用一侧取反把“同一电方向”统一成轮子前进。
 */
void Actuator_SetDirInv(uint8_t mask);
uint8_t Actuator_GetDirInv(void);

void Actuator_Grab(void);
void Actuator_Place(void);
uint8_t Actuator_ArmIsDone(void);

/** 机械臂故障码：0 正常；非 0 表示动作表卡住/越界/通讯故障 */
uint8_t Actuator_ArmFault(void);



/** 主循环轮询占位（消化总线事件）；不加延时 */
void Actuator_Poll(void);

/**
 * 假启动键：无 PA0 时第一次调用返回 1。
 * 真按键仍走 Mission_StartBtn_Notify。
 */
uint8_t Actuator_StartPressed(void);

#endif /* ACTUATOR_H */
