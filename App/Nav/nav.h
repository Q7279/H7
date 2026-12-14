/**
 * @file nav.h
 * @brief 导航对外入口（Mission GOTO 只依赖本头文件）
 *
 * 数据流（MISSION_USE_NAV=1）：
 *   Mission_MotionGotoAbs → Nav_SetGoal(x,y)
 *   Mission_MotionPoll(~50ms) → Nav_SpinOnce(&odom, &body_cmd)
 *                            → Actuator_WheelVel(vx,vy,ω)
 *                            → Nav_IsArrived → MotionOnDone（不再 += s_body）
 *
 * SpinOnce 内部：
 *   路径空 → NavGlobal_Plan（禁区 + 非空 TempObs）
 *   Project 前视 + Vref → 开环积分 x/y → 旋到车体（Mission 再 WheelVel）
 *
 * 临时障：Nav_TempObsSet/Clear（外部感知填写；全 0 不参与 Plan；会作废路径）。
 * 位姿权威在 Mission 的 s_odom；本模块不单独存持续位姿。
 * Mission 发令、本模块判到位（IsArrived）；不直接调 Actuator。
 */
#ifndef NAV_H
#define NAV_H

#include <stdint.h>

#include "mecanum.h"
#include "nav_types.h"

/** 初始化全局/摩擦模块；清 active。geom 预留，当前未用 */
void Nav_Init(mec_t *geom);

/**
 * 设定世界系目标 (x,y)；清旧路径，等首次 SpinOnce 用当前位姿做可见性规划。
 * @return 0=已接受（规划延后到 SpinOnce）；非 0=拒绝（预留）
 */
uint8_t Nav_SetGoal(float x, float y);

/** 取消导航：停速度状态、清路径；Mission Hold / 故障时调 */
void Nav_Stop(void);

/** 1=已到达目标（距离与速度均小于阈值）；读后仍保持到下次 SetGoal */
uint8_t Nav_IsArrived(void);

/**
 * 跑一个控制周期（约 NAV_DWA_DT_S = 50 ms）。
 * @param pose     入：当前里程计；出：x/y 按本周期世界速度开环积分（yaw 仍由陀螺仪）
 * @param body_cmd 出：车体系速度，供 Actuator_WheelVel；可为 NULL
 */
void Nav_SpinOnce(nav_pose_t *pose, nav_twist_t *body_cmd);

/** 清空全局临时障数组（全 0），并作废当前路径 */
void Nav_TempObsClear(void);

/**
 * 写入全局临时圆障槽（感知/其他模块调用）。
 * x=y=r=0 或 r<=0：清空该槽。写完后作废路径，下一拍重规划。
 * @param idx [0, NAV_TEMP_OBS_MAX)
 */
void Nav_TempObsSet(int idx, float x, float y, float r);

#endif /* NAV_H */
