/**
 * @file mission_demo.h
 * @brief 开环整场流程调试：给现有 Mission 状态机喂“假视觉/假任务码”，只负责启停
 *
 * 用途：没有 F3 姿态/视觉时，按比赛完整流程跑一遍（抓取只用占位延时停一下）。
 * 不改 Mission 状态机；接真视觉后不要调用本模块即可。
 */
#ifndef MISSION_DEMO_H
#define MISSION_DEMO_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 从头跑整场：Mission_Init + 假启动，之后 Mission_DemoPoll 自动喂输入 */
void Mission_DemoStart(void);

/** 停止喂输入（不强制停车；停车用 Mission_EStop / Mission_MotionHold） */
void Mission_DemoStop(void);

/** 主循环调用：按当前状态注入 SetVision(0,0,0) / 假任务码 */
void Mission_DemoPoll(void);

uint8_t Mission_DemoActive(void);

#ifdef __cplusplus
}
#endif

#endif /* MISSION_DEMO_H */
