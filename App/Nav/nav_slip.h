/**
 * @file nav_slip.h
 * @brief 防打滑：摩擦圆加速度限制
 *
 * 允许合加速度 √(ax²+ay²) ≤ η·μ̂·g（见 nav_cfg 的 NAV_MU_ETA / NAV_MU_G）。
 * Filter：把 v_cmd 相对 v_prev 的 Δv/dt 若超限则同比例缩回圆内；omega 置 0。
 * 由 Nav_SpinOnce 在发车体速度前调用。
 */
#ifndef NAV_SLIP_H
#define NAV_SLIP_H

#include "nav_types.h"

/** 用 cfg 计算加速度上限 s_a_cap_mps2 = NAV_MU_ETA * NAV_MU_G */
void NavSlip_Init(void);

/**
 * 把 v_cmd 相对 v_prev 的加速度缩进摩擦圆，omega 置 0。
 * @param dt 控制周期 (s)，通常 NAV_DWA_DT_S
 */
nav_twist_t NavSlip_Filter(nav_twist_t v_prev, nav_twist_t v_cmd, float dt);

#endif /* NAV_SLIP_H */
