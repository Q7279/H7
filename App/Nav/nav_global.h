/**
 * @file nav_global.h
 * @brief 全局层：膨胀矩形可见性图 + Dijkstra + 段内梯形 v_ref
 *
 * 节点 = start/goal + 已知禁区膨胀角点 +（非空）临时圆障 AABB 角点。
 * 边 = 线段不进入任一障碍严格内部（seg_rect_hit_open）；权 = 欧氏距离。
 * 临时障：独立数组，由外部 TempObsSet 填写；x=y=r=0 为空槽，不参与 Plan。
 * 禁区与临时障进同一份 rects[]，直线挡检对二者一视同仁。
 */
#ifndef NAV_GLOBAL_H
#define NAV_GLOBAL_H

#include "nav_types.h"

/** 清空临时障数组（启动时调） */
void NavGlobal_Init(void);

/**
 * 从 start 到 goal 规划可见性最短折线，并填 path->s_cum / length。
 * @return 0=成功；非 0=无路或起终点落在膨胀禁区/临时障内部
 */
int NavGlobal_Plan(nav_vec2_t start, nav_vec2_t goal, nav_path_t *path);

/**
 * 弧长 s 处参考速率 (m/s)。
 * 每段独立梯形：段首 NAV_SEG_V0_MPS、段末 0，峰值 NAV_VMAX_MPS，加速度 NAV_AMAX_MPS2。
 * 非终点折点半开 + SWITCH 贴边归下一段起步。
 */
float NavGlobal_Vref(const nav_path_t *path, float s);

/**
 * 把 pose 投影到折线：最近弧长 → *s_out；再沿弧长前视 NAV_LOOKAHEAD_M → *carrot。
 * 跟踪朝 carrot，而不是朝脚边最近点。
 */
void NavGlobal_Project(const nav_path_t *path, nav_vec2_t pose, float *s_out,
                       nav_vec2_t *carrot);

/** 清空全部临时障槽（置 0） */
void NavGlobal_TempObsClear(void);

/**
 * 写入第 idx 个临时圆障（世界系圆心 + 自身半径，不含车体膨胀）。
 * r<=0：清空该槽。膨胀在 Plan 的 circle_to_aabb 里加 NAV_ROBOT_R_M。
 * @param idx [0, NAV_TEMP_OBS_MAX)
 */
void NavGlobal_TempObsSet(int idx, float x, float y, float r);

#endif /* NAV_GLOBAL_H */
