/**
 * @file zdt_test_cfg.h
 * @brief ZDT 联调开关（默认全 0；测完改回 0，避免上电动电机）
 */
#ifndef ZDT_TEST_CFG_H
#define ZDT_TEST_CFG_H

/** 1=初始化 USART2 并做 4 地址版本探测（只读，不动电机） */
#ifndef ZDT_BUS_TEST
#define ZDT_BUS_TEST 0
#endif

/** 1=4 地址探测后再跑单电机动作测试（地址 2，会动电机） */
#ifndef ZDT_BUS_MOVE_TEST
#define ZDT_BUS_MOVE_TEST 0
#endif

/** 1=十组速度用例：多机速度帧 + A4 转速读回（会动 A4；需 ACTUATOR_ZDT_VEL=1） */
#ifndef ZDT_SPEED_TEST
#define ZDT_SPEED_TEST 0
#endif

#endif /* ZDT_TEST_CFG_H */
