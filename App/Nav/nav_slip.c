/**
 * @file nav_slip.c
 * @brief 摩擦圆：合加速度限制，防麦轮指令突变打滑
 *
 * s_a_cap_mps2 = NAV_MU_ETA * NAV_MU_G（Init 时算好）。
 * Filter：ax=(vx_cmd−vx_prev)/dt，|a| 超限则 scale=s_a_cap/|a|，
 *         新速度 = v_prev + a*scale*dt。
 */
#include "nav_slip.h"

#include <math.h>

/** 合加速度上限 (m/s^2) */
static float s_a_cap_mps2;

void NavSlip_Init(void)
{
  s_a_cap_mps2 = NAV_MU_ETA * NAV_MU_G;
  if (s_a_cap_mps2 < 0.1f)
  {
    s_a_cap_mps2 = 0.1f;
  }
}

nav_twist_t NavSlip_Filter(nav_twist_t v_prev, nav_twist_t v_cmd, float dt)
{
  float ax, ay, a, scale;
  nav_twist_t out = v_cmd;

  if (dt < 1e-4f)
  {
    return out;
  }
  ax = (v_cmd.vx - v_prev.vx) / dt;
  ay = (v_cmd.vy - v_prev.vy) / dt;
  a = sqrtf(ax * ax + ay * ay);
  if (a > s_a_cap_mps2 && a > 1e-6f)
  {
    scale = s_a_cap_mps2 / a;
    out.vx = v_prev.vx + ax * scale * dt;
    out.vy = v_prev.vy + ay * scale * dt;
  }
  out.omega = 0.0f;
  return out;
}
