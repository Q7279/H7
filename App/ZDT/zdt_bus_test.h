/**
 * @file zdt_bus_test.h
 * @brief ZDT 总线联调：4 地址版本探测（默认）+ 单电机动作测试（可选）
 */
#ifndef ZDT_BUS_TEST_H
#define ZDT_BUS_TEST_H

#include "zdt_test_cfg.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 依次读地址 1..4 的版本（0x1F），结果打 USART1（COM10）
 * @note 只读，不使能/不转动；地址 i 有电机时应回 `A i OK fw=1.0.3 ... rx_len=7`
 *       结果同时存 g_zdt_scan[]，无串口时可用 SWD 读
 */
void ZDT_BusScan_Run(void);

/**
 * @brief 地址 2 动作测试：读版本 → 使能 → Emm 速度 60 RPM → 2 s → 停止
 * @note 会真的驱动电机，务必架空/固定
 */
void ZDT_BusTest_Run(void);

#ifdef __cplusplus
}
#endif

#endif /* ZDT_BUS_TEST_H */
