/**
 * @file mecanum.c
 * @brief 麦轮正/逆解算（车体位移/速度 ↔ 轮转角 θ 或角速度）
 *
 * 约定：车体系 x 前、y 左、yaw 逆时针为正；轮角/角速度单位 rad（或 rad/s）。
 * L = lx + ly（半轴距之和）；R 为轮半径(m)。
 *
 * 逆解（车体 → 轮）：
 *   LF = ( x - y - L·yaw ) / R
 *   RF = ( x + y + L·yaw ) / R
 *   LB = ( x + y - L·yaw ) / R
 *   RB = ( x - y + L·yaw ) / R
 */
#include "mecanum.h"

#include <math.h>

#define MEC_PI 3.14159265f

/**
 * @brief 车体位姿增量 → 四轮转角 (rad)
 * @note |R|≈0 时输出全 0，避免除零
 */
void Mec_Inv(const mec_t *p, const mec_body_t *in, mec_wheel_t *out)
{
  float L;
  float inv_R;

  if (p == 0 || in == 0 || out == 0)
  {
    return;
  }

  if (fabsf(p->R) < 1e-6f)
  {
    out->LF = out->RF = out->LB = out->RB = 0.0f;
    return;
  }

  L = p->lx + p->ly;
  inv_R = 1.0f / p->R;

  out->LF = (in->x - in->y - L * in->yaw) * inv_R;
  out->RF = (in->x + in->y + L * in->yaw) * inv_R;
  out->LB = (in->x + in->y - L * in->yaw) * inv_R;
  out->RB = (in->x - in->y + L * in->yaw) * inv_R;
}

/**
 * @brief 车体速度 → 四轮角速度 (rad/s)；内部复用 Mec_Inv
 */
void Mec_InvVel(const mec_t *p, float vx, float vy, float omega, mec_wheel_t *w_out)
{
  mec_body_t in;

  if (w_out == 0)
  {
    return;
  }
  in.x = vx;
  in.y = vy;
  in.yaw = omega;
  Mec_Inv(p, &in, w_out);
}

/**
 * @brief 等比缩放四轮速度，使 |ω|_max ≤ w_max
 * @return 缩放前最大 |ω|；若未超限则返回该最大值且不改写
 */
float Mec_ScaleWheelVel(mec_wheel_t *w, float w_max)
{
  float m;
  float scale;

  if (w == 0 || w_max < 1e-6f)
  {
    return 0.0f;
  }

  m = fmaxf(fmaxf(fabsf(w->LF), fabsf(w->RF)),
            fmaxf(fabsf(w->LB), fabsf(w->RB)));
  if (m <= w_max)
  {
    return m;
  }

  scale = w_max / m;
  w->LF *= scale;
  w->RF *= scale;
  w->LB *= scale;
  w->RB *= scale;
  return w_max;
}

/**
 * @brief 四轮转角 → 车体位移（正解）
 * @note s=θ·R 为轮心弧长；yaw = (−LF+RF−LB+RB)·R/(4L)
 */
void Mec_Fwd(const mec_t *p, const mec_wheel_t *in, mec_body_t *out)
{
  float L;
  float s_LF, s_RF, s_LB, s_RB;

  if (p == 0 || in == 0 || out == 0)
  {
    return;
  }

  /* s = θ·R：轮心走过的弧长 */
  s_LF = in->LF * p->R;
  s_RF = in->RF * p->R;
  s_LB = in->LB * p->R;
  s_RB = in->RB * p->R;

  L = p->lx + p->ly;
  out->x = (s_LF + s_RF + s_LB + s_RB) * 0.25f;
  out->y = (-s_LF + s_RF + s_LB - s_RB) * 0.25f;
  out->yaw = (fabsf(L) > 1e-6f)
                 ? (-s_LF + s_RF - s_LB + s_RB) * 0.25f / L
                 : 0.0f;
}

/** rad → deg（四轮各自换算） */
void Mec_ToDeg(const mec_wheel_t *rad, mec_wheel_t *deg)
{
  float k;

  if (rad == 0 || deg == 0)
  {
    return;
  }

  k = 180.0f / MEC_PI;
  deg->LF = rad->LF * k;
  deg->RF = rad->RF * k;
  deg->LB = rad->LB * k;
  deg->RB = rad->RB * k;
}

/** rad → 转数 (rev) */
void Mec_ToRev(const mec_wheel_t *rad, mec_wheel_t *rev)
{
  float k;

  if (rad == 0 || rev == 0)
  {
    return;
  }

  k = 1.0f / (2.0f * MEC_PI);
  rev->LF = rad->LF * k;
  rev->RF = rad->RF * k;
  rev->LB = rad->LB * k;
  rev->RB = rad->RB * k;
}
