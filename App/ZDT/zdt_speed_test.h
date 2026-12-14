/**
 * @file zdt_speed_test.h
 * @brief 十组速度用例：四轮多机速度帧 + 地址 4 转速读回（需 ACTUATOR_ZDT_VEL=1）
 *
 * 每个用例：Actuator_WheelVel(vx,vy,ω) → Actuator_Poll() 真发使能/速度帧
 * → 读 A4 的 0x35 转速，校验方向/幅值；同时抓 37 字节速度帧检查 A1..A4 子包。
 * 结果存 g_zdt_speed_case[10]，串口不通时用 SWD 读。
 *
 * 2026-11-20 实测（A4，12 V，从静止到 ±5%）：
 *   accel=10  : 95 rpm 1191 ms / 191 rpm 2367 ms
 *   accel=200 : 95 rpm  309 ms / 191 rpm  561 ms（默认已改 200）
 * 复测方法：ZDT_SPEED_TEST=1、ACTUATOR_ZDT_VEL=1，App_Init 调
 * ZDT_SpeedTest_Rest_Run()；结果看串口 `[rest]` 或 g_zdt_rest_case[]。
 */
#ifndef ZDT_SPEED_TEST_H
#define ZDT_SPEED_TEST_H

#include <stdint.h>

#include "zdt_test_cfg.h"

/** 跑十组用例（会动 A4；需架空/固定） */
void ZDT_SpeedTest_Run(void);

/** 从静止起步测关键档位调速时间（会动 A4） */
void ZDT_SpeedTest_Rest_Run(void);

/** 由 zdt_cmd.c 的 multi_send_only 在发送成功后回调（抓帧用） */
void ZDT_SpeedTest_OnFrame(const uint8_t *frame, uint16_t len);

#endif /* ZDT_SPEED_TEST_H */
