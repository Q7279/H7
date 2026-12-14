/**
 * @file nav.c
 * @brief 导航运行时：串起全局跟踪 + 摩擦滤波 + 开环积分
 *
 * 静态状态（本文件）：
 *   s_path      当前全局折线；n<2 表示尚未 Plan 或已作废
 *   s_goal      SetGoal 写入的世界系终点
 *   s_v_prev_w  上一拍世界系速度（摩擦滤波用）
 *   s_active    1=导航进行中
 *   s_arrived   1=已到位（IsArrived 读）
 *
 * 调用方：mission_motion.c（GotoAbs / Poll / Hold）
 */
#include "nav.h"

#include <math.h>

#include "nav_global.h"
#include "nav_slip.h"

static nav_path_t s_path;
static nav_vec2_t s_goal;
static nav_twist_t s_v_prev_w;
static uint8_t s_active;
static uint8_t s_arrived;

/** 清上一拍世界系速度（Init / SetGoal / Stop / 到位共用） */
static void nav_clear_speed(void)
{
  s_v_prev_w.vx = 0.0f;
  s_v_prev_w.vy = 0.0f;
  s_v_prev_w.omega = 0.0f;
}

void Nav_Init(mec_t *geom)
{
  (void)geom;
  s_active = 0U;
  s_arrived = 0U;
  nav_clear_speed();
  NavGlobal_Init();
  NavSlip_Init();
}

void Nav_TempObsClear(void)
{
  NavGlobal_TempObsClear();
  s_path.n = 0; /* 作废路径，逼下一拍重规划 */
}

void Nav_TempObsSet(int idx, float x, float y, float r)
{
  NavGlobal_TempObsSet(idx, x, y, r);
  s_path.n = 0;
}

uint8_t Nav_SetGoal(float x, float y)
{
  s_goal.x = x;
  s_goal.y = y;
  s_active = 1U;
  s_arrived = 0U;
  nav_clear_speed();
  s_path.n = 0;
  return 0U;
}

void Nav_Stop(void)
{
  s_active = 0U;
  s_arrived = 0U;
  nav_clear_speed();
  s_path.n = 0;
}

uint8_t Nav_IsArrived(void)
{
  return s_arrived;
}

/**
 * 世界系速度 → 车体系（绕 yaw 旋转）；导航段 omega 强制 0。
 * Mission 侧 yaw 来自陀螺仪，不在此积分。
 */
static void world_to_body(float yaw, nav_twist_t vw, nav_twist_t *vb)
{
  float c = cosf(yaw);
  float s = sinf(yaw);

  vb->vx = c * vw.vx + s * vw.vy;
  vb->vy = -s * vw.vx + c * vw.vy;
  vb->omega = 0.0f;
}

void Nav_SpinOnce(nav_pose_t *pose, nav_twist_t *body_cmd)
{
  nav_vec2_t p2, carrot, goal;
  nav_twist_t v_seed_w, v_filt;
  float s_along, vref, dx, dy, dist, nx, ny, len;

  if (body_cmd != 0)
  {
    body_cmd->vx = 0.0f;
    body_cmd->vy = 0.0f;
    body_cmd->omega = 0.0f;
  }
  if (pose == 0 || s_active == 0U)
  {
    return;
  }

  p2.x = pose->x;
  p2.y = pose->y;
  goal = s_goal;

  /* ---- 1. 无有效路径则可见性规划 ---- */
  if (s_path.n < 2)
  {
    if (NavGlobal_Plan(p2, goal, &s_path) != 0)
    {
      s_arrived = 0U;
      return;
    }
  }

  /* ---- 2. 到位判据：距离 + 速度都够小 ---- */
  dx = goal.x - pose->x;
  dy = goal.y - pose->y;
  dist = sqrtf(dx * dx + dy * dy);
  if (dist < NAV_ARRIVE_EPS_M &&
      sqrtf(s_v_prev_w.vx * s_v_prev_w.vx + s_v_prev_w.vy * s_v_prev_w.vy) < NAV_ARRIVE_V_EPS)
  {
    s_arrived = 1U;
    s_active = 0U;
    nav_clear_speed();
    if (body_cmd != 0)
    {
      body_cmd->vx = 0.0f;
      body_cmd->vy = 0.0f;
      body_cmd->omega = 0.0f;
    }
    return;
  }

  /* ---- 3. 投影弧长 + 前视点；取段内梯形参考速 ---- */
  NavGlobal_Project(&s_path, p2, &s_along, &carrot);
  vref = NavGlobal_Vref(&s_path, s_along);

  /* ---- 4. 朝 carrot（退化则朝 goal）单位方向 × vref → 世界系 seed ---- */
  nx = carrot.x - pose->x;
  ny = carrot.y - pose->y;
  len = sqrtf(nx * nx + ny * ny);
  if (len < 1e-4f)
  {
    nx = goal.x - pose->x;
    ny = goal.y - pose->y;
    len = sqrtf(nx * nx + ny * ny);
  }
  if (len > 1e-4f)
  {
    nx /= len;
    ny /= len;
  }
  else
  {
    nx = 0.0f;
    ny = 0.0f;
  }
  /* 段端梯形 vref→0，未到目标时给最小推进，避免卡死 */
  if (vref < NAV_MIN_VREF_MPS && dist > NAV_ARRIVE_EPS_M)
  {
    vref = NAV_CREEP_MPS;
  }
  v_seed_w.vx = vref * nx;
  v_seed_w.vy = vref * ny;
  v_seed_w.omega = 0.0f;

  /* ---- 5. 摩擦圆限加速度 ---- */
  v_filt = NavSlip_Filter(s_v_prev_w, v_seed_w, NAV_DWA_DT_S);
  s_v_prev_w = v_filt;

  /* ---- 6. 世界系开环积分 x/y（写回 pose，由 Mission 同步到 s_odom） ---- */
  pose->x += v_filt.vx * NAV_DWA_DT_S;
  pose->y += v_filt.vy * NAV_DWA_DT_S;

  if (body_cmd != 0)
  {
    world_to_body(pose->yaw, v_filt, body_cmd);
  }
}
