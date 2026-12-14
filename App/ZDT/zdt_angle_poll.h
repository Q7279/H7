/**
 * @file zdt_angle_poll.h
 * @brief 非阻塞轮询四轮实时位置（0x36），避免总线回包打架
 */
#ifndef ZDT_ANGLE_POLL_H
#define ZDT_ANGLE_POLL_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/** 设置四轮地址并复位轮询状态（默认 1..4） */
void ZDT_AnglePoll_Init(const uint8_t addr[4]);

/** 主循环调用：推进一拍非阻塞读；总线忙时直接返回 */
void ZDT_AnglePoll_Step(void);

/**
 * 取某轮最新位置。
 * @param idx 0..3
 * @param counts Emm 累计计数（带符号）；可为 NULL
 * @param deg_out 角度 deg = counts*360/65536；可为 NULL
 * @return 1=该轮至少成功读过一次
 */
uint8_t ZDT_AnglePoll_Get(uint8_t idx, int32_t *counts, float *deg_out);

#ifdef __cplusplus
}
#endif

#endif /* ZDT_ANGLE_POLL_H */
