/**
 * @file nav_selftest.c
 * @brief 地图/路径离线自检：站点解析 + 规划 + 模拟跟踪 + 独立采样校验
 *
 * 只依赖 USART1 打印；不碰电机/舵机/视觉/陀螺。
 * 打开：nav_selftest.h 的 NAV_SELFTEST 置 1（或编译加 -DNAV_SELFTEST=1），
 * 烧录后看 COM10 的 [navt] 行；关掉后本文件只剩空的 Nav_Selftest_Run。
 *
 * 注意：长度/误差一律按整数 mm 打印（newlib-nano 的 vsnprintf 默认不含浮点）。
 */
#include "nav_selftest.h"

#if NAV_SELFTEST

#include <math.h>

#include "dbg.h"
#include "mission_waypoints.h"
#include "nav.h"
#include "nav_global.h"

/** 沿折线采样步长 (m) */
#define SELFTEST_SAMPLE_M 0.01f
/** 单条路线模拟跟踪上限（拍，50 ms/拍） */
#define SELFTEST_MAX_STEPS 600
/** 临时障半径 (m) */
#define SELFTEST_TEMP_R_M 0.05f
/** 跟踪轨迹校验容差 (m)：朝前视点走会在折点切角，给 5 cm 余量 */
#define SELFTEST_TRACK_SHRINK_M 0.05f

/*
 * 独立副本：4 块禁区原始矩形（与 nav_global.c 的 s_raw_rects 相同数值）。
 * 故意不复用 nav_global.c 的挡检，避免“自己验自己”；
 * 改场地禁区时两处都要改，改漏会在这里报 FAIL（是提醒，不是 bug）。
 */
static const float s_check_raw[4][4] = {
    {0.55f, 0.55f, 1.00f, 1.00f}, /* 左下 */
    {1.40f, 0.55f, 1.85f, 1.00f}, /* 右下 */
    {0.55f, 1.40f, 1.00f, 1.85f}, /* 左上 */
    {1.40f, 1.40f, 1.85f, 1.85f}, /* 右上 */
};

/** 1=点落在任一“膨胀禁区”内部；shrink 用来给跟踪轨迹放宽校验 */
static uint8_t point_in_rects(float x, float y, float shrink)
{
  const float d = NAV_ROBOT_R_M - shrink;
  int i;

  for (i = 0; i < 4; i++)
  {
    if (x > s_check_raw[i][0] - d && x < s_check_raw[i][2] + d &&
        y > s_check_raw[i][1] - d && y < s_check_raw[i][3] + d)
    {
      return 1U;
    }
  }
  return 0U;
}

/** 1=点落在“圆障+车体半径”的 AABB 内部 */
static uint8_t point_in_circle_aabb(float x, float y, float cx, float cy, float cr)
{
  float R = cr + NAV_ROBOT_R_M;

  return (x > cx - R && x < cx + R && y > cy - R && y < cy + R) ? 1U : 0U;
}

/** 折线每 SELFTEST_SAMPLE_M 采样：1=全程不在禁区内部 */
static uint8_t path_clear(const nav_path_t *path, float shrink)
{
  int i;

  for (i = 1; i < path->n; i++)
  {
    float dx = path->pts[i].x - path->pts[i - 1].x;
    float dy = path->pts[i].y - path->pts[i - 1].y;
    float len = sqrtf(dx * dx + dy * dy);
    int steps = (int)(len / SELFTEST_SAMPLE_M) + 1;
    int k;

    for (k = 0; k <= steps; k++)
    {
      float u = (float)k / (float)steps;

      if (point_in_rects(path->pts[i - 1].x + u * dx,
                         path->pts[i - 1].y + u * dy, shrink) != 0U)
      {
        return 0U;
      }
    }
  }
  return 1U;
}

/** 折线采样：1=全程不在圆障 AABB 内部 */
static uint8_t path_clear_circle(const nav_path_t *path, float cx, float cy, float cr)
{
  int i;

  for (i = 1; i < path->n; i++)
  {
    float dx = path->pts[i].x - path->pts[i - 1].x;
    float dy = path->pts[i].y - path->pts[i - 1].y;
    float len = sqrtf(dx * dx + dy * dy);
    int steps = (int)(len / SELFTEST_SAMPLE_M) + 1;
    int k;

    for (k = 0; k <= steps; k++)
    {
      float u = (float)k / (float)steps;

      if (point_in_circle_aabb(path->pts[i - 1].x + u * dx,
                               path->pts[i - 1].y + u * dy, cx, cy, cr) != 0U)
      {
        return 0U;
      }
    }
  }
  return 1U;
}

/** Vref 合法性：0≤v≤VMAX，终点→0 */
static uint8_t vref_sane(const nav_path_t *path)
{
  float s;

  for (s = 0.0f; s <= path->length; s += SELFTEST_SAMPLE_M)
  {
    float v = NavGlobal_Vref(path, s);

    if (!(v >= 0.0f) || v > NAV_VMAX_MPS + 1.0e-4f)
    {
      return 0U;
    }
  }
  return (NavGlobal_Vref(path, path->length) <= 1.0e-3f) ? 1U : 0U;
}

/** 站点表 + 上下文解析（不涉及导航） */
static uint8_t waypoints_ok(void)
{
  mission_pose_t p;
  uint8_t ok = 1U;

  p = Mission_ResolveGoto(WPCTX_GOTO_QR, 1U, 0U, 0U, 2U, 0U);
  if (p.valid == 0U || p.x != MISSION_WP[WP_QR].x)
  {
    ok = 0U;
  }
  p = Mission_ResolveGoto(WPCTX_GOTO_RAW, 1U, 0U, 0U, 2U, 1U);
  if (p.x != MISSION_WP[WP_PLACE_ROUGH].x)
  {
    ok = 0U;
  }
  p = Mission_ResolveGoto(WPCTX_GOTO_PLACE, 1U, 0U, 0U, 1U, 0U); /* 环1 → -0.08 m */
  if (fabsf(p.y - (MISSION_WP[WP_PLACE_ROUGH].y - 0.08f)) > 1.0e-6f)
  {
    ok = 0U;
  }
  p = Mission_ResolveGoto(WPCTX_GOTO_PLACE, 1U, 0U, 0U, 3U, 0U); /* 环3 → +0.08 m */
  if (fabsf(p.y - (MISSION_WP[WP_PLACE_ROUGH].y + 0.08f)) > 1.0e-6f)
  {
    ok = 0U;
  }
  p = Mission_ResolveGoto(WPCTX_GOTO_PLACE, 1U, 0U, 0U, 0U, 0U); /* 环号非法 → 中心 */
  if (fabsf(p.y - MISSION_WP[WP_PLACE_ROUGH].y) > 1.0e-6f)
  {
    ok = 0U;
  }
  p = Mission_ResolveGoto(WPCTX_IDLE, 1U, 0U, 0U, 2U, 0U); /* 非 GOTO 上下文 → invalid */
  if (p.valid != 0U)
  {
    ok = 0U;
  }
  return ok;
}

/** 一条路线：规划 + 路径/Vref 校验 + 模拟 50 ms 跟踪 */
static uint8_t run_route(const char *name, float gx, float gy)
{
  nav_path_t path;
  nav_vec2_t start, goal;
  nav_pose_t pose;
  nav_twist_t body;
  uint8_t ok = 1U;
  uint8_t arrived = 0U;
  float err;
  int steps;
  int i;

  start.x = MISSION_WP[WP_HOME].x;
  start.y = MISSION_WP[WP_HOME].y;
  goal.x = gx;
  goal.y = gy;

  if (NavGlobal_Plan(start, goal, &path) != 0)
  {
    DBG_Printf("[navt] %s plan=FAIL\r\n", name);
    return 0U;
  }
  if (path_clear(&path, 0.0f) == 0U || vref_sane(&path) == 0U)
  {
    ok = 0U;
  }

  /* 位姿由 SpinOnce 开环积分；body 只是输出，不参与仿真 */
  pose.x = start.x;
  pose.y = start.y;
  pose.yaw = 0.0f;
  Nav_Init(0);
  (void)Nav_SetGoal(goal.x, goal.y);

  for (i = 0; i < SELFTEST_MAX_STEPS; i++)
  {
    Nav_SpinOnce(&pose, &body);
    if (point_in_rects(pose.x, pose.y, SELFTEST_TRACK_SHRINK_M) != 0U)
    {
      ok = 0U;
      break;
    }
    if (Nav_IsArrived() != 0U)
    {
      arrived = 1U;
      break;
    }
  }
  steps = i;

  err = sqrtf((pose.x - goal.x) * (pose.x - goal.x) +
              (pose.y - goal.y) * (pose.y - goal.y));
  if (arrived == 0U || err > NAV_ARRIVE_EPS_M)
  {
    ok = 0U;
  }

  DBG_Printf("[navt] %s n=%d len=%dmm steps=%d err=%dmm %s\r\n", name, path.n,
             (int)(path.length * 1000.0f + 0.5f), steps,
             (int)(err * 1000.0f + 0.5f), (ok != 0U) ? "PASS" : "FAIL");
  return ok;
}

/**
 * 临时障：先规划基线，再在“最长段中点”放一个圆障（保证基线被挡），
 * 重规划应绕行、变长且不穿障。
 */
static uint8_t run_temp_obs(void)
{
  nav_path_t base, detour;
  nav_vec2_t start, goal, mid = {0.0f, 0.0f};
  float best_len = -1.0f;
  uint8_t ok = 1U;
  int i;

  start.x = MISSION_WP[WP_HOME].x;
  start.y = MISSION_WP[WP_HOME].y;
  goal.x = MISSION_WP[WP_PLACE_ROUGH].x;
  goal.y = MISSION_WP[WP_PLACE_ROUGH].y;

  Nav_TempObsClear();
  if (NavGlobal_Plan(start, goal, &base) != 0)
  {
    DBG_Print("[navt] temp base=FAIL\r\n");
    return 0U;
  }

  for (i = 1; i < base.n; i++)
  {
    float dx = base.pts[i].x - base.pts[i - 1].x;
    float dy = base.pts[i].y - base.pts[i - 1].y;
    float len = sqrtf(dx * dx + dy * dy);

    if (len > best_len)
    {
      best_len = len;
      mid.x = 0.5f * (base.pts[i].x + base.pts[i - 1].x);
      mid.y = 0.5f * (base.pts[i].y + base.pts[i - 1].y);
    }
  }

  Nav_TempObsSet(0, mid.x, mid.y, SELFTEST_TEMP_R_M);

  if (path_clear_circle(&base, mid.x, mid.y, SELFTEST_TEMP_R_M) != 0U)
  {
    ok = 0U; /* 基线本该被挡：说明中点没落进 AABB，用例选错了 */
  }
  if (NavGlobal_Plan(start, goal, &detour) != 0)
  {
    ok = 0U;
    DBG_Print("[navt] temp detour=FAIL\r\n");
  }
  else
  {
    if (path_clear(&detour, 0.0f) == 0U ||
        path_clear_circle(&detour, mid.x, mid.y, SELFTEST_TEMP_R_M) == 0U)
    {
      ok = 0U;
    }
    if (detour.length <= base.length + 1.0e-4f)
    {
      ok = 0U; /* 挡了路却不变长，说明没用上临时障 */
    }
  }

  Nav_TempObsClear();

  DBG_Printf("[navt] temp at(%d,%d)mm base=%dmm detour=%dmm %s\r\n",
             (int)(mid.x * 1000.0f + 0.5f), (int)(mid.y * 1000.0f + 0.5f),
             (int)(base.length * 1000.0f + 0.5f),
             (int)(detour.length * 1000.0f + 0.5f),
             (ok != 0U) ? "PASS" : "FAIL");
  return ok;
}

void Nav_Selftest_Run(void)
{
  uint8_t fails = 0U;

  DBG_Print("[navt] map/path selftest\r\n");

  if (waypoints_ok() == 0U)
  {
    fails++;
    DBG_Print("[navt] waypoints FAIL\r\n");
  }
  else
  {
    DBG_Print("[navt] waypoints PASS\r\n");
  }

  fails += (uint8_t)(run_route("QR", MISSION_WP[WP_QR].x, MISSION_WP[WP_QR].y) == 0U);
  fails += (uint8_t)(run_route("RAW", MISSION_WP[WP_RAW].x, MISSION_WP[WP_RAW].y) == 0U);
  fails += (uint8_t)(run_route("PLACE_ROUGH", MISSION_WP[WP_PLACE_ROUGH].x,
                               MISSION_WP[WP_PLACE_ROUGH].y) == 0U);
  fails += (uint8_t)(run_route("PLACE_TEMP", MISSION_WP[WP_PLACE_TEMP].x,
                               MISSION_WP[WP_PLACE_TEMP].y) == 0U);
  fails += (uint8_t)(run_temp_obs() == 0U);

  DBG_Printf("[navt] ALL %s (fails=%u)\r\n", (fails == 0U) ? "PASS" : "FAIL",
             (unsigned)fails);
}

#else /* NAV_SELFTEST == 0 */

void Nav_Selftest_Run(void)
{
  /* 生产构建不跑离线自检 */
}

#endif /* NAV_SELFTEST */
