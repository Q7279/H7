/**
 * @file mission.h
 * @brief 底盘主控整场任务流程（智能搬运状态机对外接口）
 *
 * 主循环典型用法：
 *   Mission_Init();
 *   while (1) {
 *     // 可选：Mission_SetVision / Mission_SetTaskString
 *     Mission_CommPoll();
 *     Mission_Step();
 *   }
 * 一键启动：PA0 下降沿 EXTI → Mission_StartBtn_Notify() 置标志
 */
#ifndef MISSION_H
#define MISSION_H

#ifdef __cplusplus
extern "C" {
#endif

#include <stdint.h>

#include "mission_motion.h"
#include "mission_taskcode.h"

/**
 * 整场任务阶段 g_state（数值需与 mission_waypoints.h 中 WPCTX_* 一致）
 * 主线：IDLE → 去码 → 读码 → 每批(原料装车→粗加工放下→粗加工拿起→存放) ×2 → 回家 → DONE
 * 任一运行段超时/失败可进 FAULT
 */
typedef enum {
  ST_IDLE = 0,   /* 启停区待机：等一键启动；不检超时；下一态 ST_GOTO_QR */
  ST_GOTO_QR,    /* 开环走到二维码板前：忙闲到点后 → ST_ALIGN_QR */
  ST_ALIGN_QR,   /* 用视觉偏差微调对准码板：对准成功 → ST_READ_QR；次数用尽/超时 → FAULT */
  ST_READ_QR,    /* 等任务码字符串并解析存入 g_task：成功 → ST_GOTO_RAW；格式错 → FAULT */
  ST_GOTO_RAW,   /* 开环走到抓取位：pick=0 原料，pick=1 粗加工；到点 → ST_ALIGN_RAW */
  ST_ALIGN_RAW,  /* 视觉微调抓取位：对准成功 → ST_GRAB */
  ST_GRAB,       /* 夹爪抓取中（HOLD）：Actuator_ArmIsDone → ST_GOTO_PLACE */
  ST_GOTO_PLACE, /* 开环走到放置点：phase 0 粗加工 / 1 存放；环号现固定 2；到点 → ST_ALIGN_PLACE */
  ST_ALIGN_PLACE,/* 视觉微调圆环：对准成功 → ST_PLACE */
  ST_PLACE,      /* 夹爪放置中（HOLD）：Actuator_ArmIsDone → ST_BATCH_NEXT */
  ST_BATCH_NEXT, /* 粗加工放完置 pick 再抓；存放放完翻批或回家 */
  ST_GOTO_HOME,  /* 开环回启停区：到点 → ST_DONE */
  ST_DONE,       /* 本轮正常结束：停机等待；不检超时 */
  ST_FAULT       /* 故障/超时停机：OLED 显示 FAULT n；再启动则 Mission_Init 回 IDLE */
} mission_state_t;

/** 复位状态机、超时、里程计；上电后调用一次 */
void Mission_Init(void);

/** 总线/执行器轮询 + MotionPoll（Actuator_WheelIsDone→OnDone）；须在 Mission_Step 前调用 */
void Mission_CommPoll(void);

/** 非阻塞跑一步状态机 */
void Mission_Step(void);

/**
 * 写入一帧视觉偏差（车体系：dx/dy 米，dyaw 弧度）
 * ALIGN_* 阶段读到 fresh 后用于判定或 Nudge
 */
void Mission_SetVision(float dx, float dy, float dyaw);

/**
 * 写入待解析任务码原文，例如 "452+321+254+312"
 * 在 ST_READ_QR 中调用 Mission_TaskParse
 */
void Mission_SetTaskString(const char *s);

/**
 * 一键启动 EXTI 回调里调用：置位启动标志
 * 由 HAL_GPIO_EXTI_Callback(PA0) 转发
 */
void Mission_StartBtn_Notify(void);

const mission_taskcode_t *Mission_GetTask(void);

mission_state_t Mission_GetState(void);
mission_fault_t Mission_GetFault(void);
/** 当前状态名（静态字符串，给串口调试打印） */
const char *Mission_StateName(void);
/** 急停：停底盘、进 FAULT；再按 r/按钮重新 Init */
void Mission_EStop(void);
/** 停车回 IDLE（不重置位姿，调试用；急停后先 c 再 g） */
void Mission_AbortToIdle(void);

#ifdef __cplusplus
}
#endif

#endif /* MISSION_H */
