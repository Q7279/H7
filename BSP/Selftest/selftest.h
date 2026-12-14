/**
 * @file selftest.h
 * @brief 板级自检（心跳等）；生产流程默认只保留心跳，可整体关掉
 */
#ifndef SELFTEST_H
#define SELFTEST_H

#ifndef BOARD_SELFTEST
#define BOARD_SELFTEST 1
#endif

void Selftest_Init(void);
void Selftest_Loop(void);

#endif /* SELFTEST_H */
