/**
 * @file nav_selftest.h
 * @brief 地图/路径离线自检（默认关闭；只需要 USART1，不需要电机/舵机/视觉）
 */
#ifndef NAV_SELFTEST_H
#define NAV_SELFTEST_H

/** 1=App_Init 里跑 Nav_Selftest_Run（固定场景，打印 PASS/FAIL）；生产保持 0 */
#ifndef NAV_SELFTEST
#define NAV_SELFTEST 0
#endif

/** 跑固定场景并打印 PASS/FAIL；NAV_SELFTEST=0 时为空实现 */
void Nav_Selftest_Run(void);

#endif /* NAV_SELFTEST_H */
