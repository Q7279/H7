/**
 * @file nav_types.h
 * @brief Nav 公共几何 / 路径 / 障碍类型（无动态内存）
 *
 * 世界系与 mission_pose_t 一致（X/Y 单位 m，yaw 逆时针 rad）。
 * 速度默认世界系，下发前在 nav.c 的 world_to_body 旋到车体。
 */
#ifndef NAV_TYPES_H
#define NAV_TYPES_H

#include <stdint.h>

#include "nav_cfg.h"

/** 平面点 (m) */
typedef struct {
  float x; /* 世界系 X (m) */
  float y; /* 世界系 Y (m) */
} nav_vec2_t;

/** 位姿：x/y(m)，yaw(rad)；导航段通常锁 yaw、omega≈0 */
typedef struct {
  float x;
  float y;
  float yaw;
} nav_pose_t;

/** 速度指令：vx/vy(m/s)，omega(rad/s)；导航常态 omega=0 */
typedef struct {
  float vx;
  float vy;
  float omega;
} nav_twist_t;

/**
 * 静止圆障：中心 o + 半径 r(m)。
 * 全局临时障内部用 {x,y,r}；本类型保留给外部接口/文档对齐。
 */
typedef struct {
  nav_vec2_t o;
  float r;
} nav_obstacle_t;

/**
 * 全局参考路径（折线，不必正交）
 * pts[0..n-1]：折点；s_cum[i]：到 pts[i] 的弧长 (m)；length = s_cum[n-1]
 * n<2：尚未规划、已作废或失败
 */
typedef struct {
  nav_vec2_t pts[NAV_PATH_MAX];
  float s_cum[NAV_PATH_MAX];
  int n;
  float length;
} nav_path_t;

#endif /* NAV_TYPES_H */
