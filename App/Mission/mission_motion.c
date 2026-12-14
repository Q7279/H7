/**
 * @file mission_motion.c
 * @brief 超时通道 + 底盘忙闲；GOTO 可选 Nav
 *
 * 静态补充：
 *   s_goto_nav     1=本段走 Nav_SpinOnce，OnDone 不累加 s_body
 *   Nav 节拍由 CtrlTick（TIM6 50ms）置位
 * 其余 s_armed/s_motion/s_odom 等见 docs/MISSION_VARS.md（F407 参考）
 */
#include "mission_motion.h"

#include <math.h>

#include "actuator.h"
#include "ctrl_tick.h"
#include "main.h"
#include "mission_cfg.h"
#include "nav.h"
#include "nav_cfg.h"
#include "pose_link.h"

/*
 * 每通道：
 *   s_armed     1=参与 TimeoutPoll
 *   s_t0_ms     计时起点
 *   s_limit_ms  允许时长
 *   s_flag      专属超时标志（Poll 置 1；Start/Act 清 0；读不清零）
 */
static uint8_t s_armed[TO_COUNT];
static uint32_t s_t0_ms[TO_COUNT];
static uint32_t s_limit_ms[TO_COUNT];
static uint8_t s_flag[TO_COUNT];

/* 运动忙闲状态（Init / motion_start / OnDone / Hold 读写） */
static motion_mode_t s_motion = MOTION_IDLE; /* 当前模式：IDLE / GOTO / NUDGE */
static uint8_t s_motion_busy = 0U;           /* 1=底盘还在走，上层等 Busy==0 */
static uint8_t s_goto_nav = 0U;              /* 1=本段 GOTO 走 Nav */

static mec_t *s_geom;         /* 麦轮几何（Init 绑定）；Goto/Nudge 逆解用 */
static mec_body_t s_body;     /* 相对位移：仅旧 Goto / Nudge；Nav-GOTO 保持 0 */
static mec_wheel_t s_wheel;   /* 本次四轮目标角；经 Actuator_WheelGoto 下发 */
static mission_pose_t s_odom; /* 外部姿态（F3-Pose）优先；无姿态时退回 Nav 开环积分 */

static float clampf(float v, float lo, float hi)
{
  if (v < lo)
  {
    return lo;
  }
  if (v > hi)
  {
    return hi;
  }
  return v;
}

static float wrap_pi(float a)
{
  while (a > 3.14159265f)
  {
    a -= 6.28318530f;
  }
  while (a <= -3.14159265f)
  {
    a += 6.28318530f;
  }
  return a;
}

/** 有新鲜外部姿态（F3-Pose）就刷新里程计；无姿态保持上次值 */
static void odom_refresh_pose(void)
{
  float x, y, w;

  if (PoseLink_IsFresh(HAL_GetTick(), MISSION_POSE_MAX_AGE_MS) == 0U)
  {
    return;
  }
  if (PoseLink_GetWorld(&x, &y, &w) != 0U)
  {
    s_odom.x = x;
    s_odom.y = y;
    s_odom.yaw = w;
    s_odom.valid = 1U;
  }
}

void Mission_TimeoutClearAll(void)
{
  uint8_t i;

  for (i = 0; i < (uint8_t)TO_COUNT; i++)
  {
    s_armed[i] = 0U;
    s_t0_ms[i] = 0U;
    s_limit_ms[i] = 0U;
    s_flag[i] = 0U;
  }
}

void Mission_TimeoutStart(mission_timeout_id_t id, uint32_t limit_ms)
{
  if (id >= TO_COUNT)
  {
    return;
  }
  s_armed[id] = 1U;
  s_t0_ms[id] = HAL_GetTick();
  s_limit_ms[id] = limit_ms;
  s_flag[id] = 0U;
}

void Mission_TimeoutPoll(void)
{
  uint8_t i;
  uint32_t now = HAL_GetTick();

  for (i = 0; i < (uint8_t)TO_COUNT; i++)
  {
    if (s_armed[i] == 0U)
    {
      continue;
    }
    if ((now - s_t0_ms[i]) >= s_limit_ms[i])
    {
      s_flag[i] = 1U; /* 置标志，继续查下一通道 */
    }
  }
}

void Mission_TimeoutAct(mission_timeout_id_t id, mission_timeout_act_t act)
{
  if (id >= TO_COUNT)
  {
    return;
  }

  if (act == TO_ACT_STOP)
  {
    s_armed[id] = 0U;
    s_flag[id] = 0U;
    return;
  }

  /* TO_ACT_RESET：未武装则空操作 */
  if (s_armed[id] == 0U)
  {
    return;
  }
  s_t0_ms[id] = HAL_GetTick();
  s_flag[id] = 0U;
}

uint8_t Mission_TimeoutFlag(mission_timeout_id_t id)
{
  if (id >= TO_COUNT)
  {
    return 0U;
  }
  return s_flag[id];
}

void Mission_MotionInit(mec_t *geom)
{
  s_geom = geom;
  s_motion = MOTION_IDLE;
  s_motion_busy = 0U;
  s_goto_nav = 0U;
  Mission_TimeoutClearAll();
  Mission_OdomReset();
  Nav_Init(geom);
}

void Mission_OdomReset(void)
{
  /* 发车在启停区：把 F3 当前局部位姿映射到场地 WP_HOME；无姿态就用 HOME */
  const mission_pose_t *home = &MISSION_WP[WP_HOME];
  float lx, ly, lr;

  /* 默认：F3 局部位姿 (0,0,0) 对应场地 WP_HOME（防止开机无帧时姿态跳到原点） */
  PoseLink_SetOrigin(home->x, home->y, home->yaw);

  if (PoseLink_IsFresh(HAL_GetTick(), MISSION_POSE_MAX_AGE_MS) != 0U &&
      PoseLink_GetLocal(&lx, &ly, &lr) != 0U)
  {
    float oyaw = wrap_pi(home->yaw - lr);
    float c = cosf(oyaw);
    float s = sinf(oyaw);

    /* 当前 F3 位姿映射到 HOME；world = R(oyaw)*local + origin */
    PoseLink_SetOrigin(home->x - (c * lx - s * ly), home->y - (s * lx + c * ly), oyaw);
  }

  s_odom.x = home->x;
  s_odom.y = home->y;
  s_odom.yaw = home->yaw;
  s_odom.valid = 1U;
}

const mission_pose_t *Mission_Odom(void)
{
  return &s_odom;
}

void Mission_OdomSet(float x, float y, float yaw)
{
  s_odom.x = x;
  s_odom.y = y;
  s_odom.yaw = yaw;
  s_odom.valid = 1U;
}

void Mission_MotionOnDone(void)
{
  odom_refresh_pose(); /* 外部姿态为准；无姿态则沿用上次 x/y */
  if (s_goto_nav == 0U && (s_motion == MOTION_GOTO || s_motion == MOTION_NUDGE))
  {
    s_odom.x += s_body.x; /* x/y 仍按原指令累加 */
    s_odom.y += s_body.y;
  }
  /* Nav 已在 SpinOnce 积分 x/y，此处不再加 s_body */
  s_motion_busy = 0U;
  s_motion = MOTION_IDLE;
  s_goto_nav = 0U;
  Mission_TimeoutAct(TO_GOTO, TO_ACT_STOP);      /* 到位即关走点超时，避免 Step 先见 flag */
  Mission_TimeoutAct(TO_NO_MOVE, TO_ACT_RESET);  /* 喂狗 */
}

uint8_t Mission_MotionBusy(void)
{
  return s_motion_busy;
}

motion_mode_t Mission_MotionMode(void)
{
  return s_motion;
}

void Mission_MotionHold(void)
{
  s_motion_busy = 0U;
  s_motion = MOTION_IDLE;
  s_goto_nav = 0U;
  Nav_Stop();
  Actuator_WheelHold(); /* 假：置 WheelIsDone=1，避免误触发后再 OnDone */
}

static void motion_start(motion_mode_t mode)
{
  s_motion = mode;
  s_motion_busy = 1U;
  Mission_TimeoutAct(TO_NO_MOVE, TO_ACT_RESET); /* 喂狗 */
  Actuator_WheelGoto(&s_wheel);
}

uint8_t Mission_MotionGotoAbs(const mission_pose_t *tgt)
{
  if (tgt == 0 || tgt->valid == 0U || s_geom == 0)
  {
    return 1U;
  }

  odom_refresh_pose();

#if MISSION_USE_NAV
  /* Nav-GOTO 只用 SetGoal(x,y)；不写 s_body（相对位移仅旧开环/Nudge） */
  s_body.x = 0.0f;
  s_body.y = 0.0f;
  s_body.yaw = 0.0f;
  s_goto_nav = 1U;
  if (Nav_SetGoal(tgt->x, tgt->y) != 0U)
  {
    s_goto_nav = 0U;
    return 1U;
  }
  s_motion = MOTION_GOTO;
  s_motion_busy = 1U;
  (void)CtrlTick_Due(); /* 清可能积压的节拍，下一拍再算控 */
  Mission_TimeoutStart(TO_GOTO, MISSION_LIMIT_GOTO_MS);
  Mission_TimeoutAct(TO_NO_MOVE, TO_ACT_RESET);
  return 0U;
#else
  s_body.x = tgt->x - s_odom.x;
  s_body.y = tgt->y - s_odom.y;
  s_body.yaw = wrap_pi(tgt->yaw - s_odom.yaw);
  s_goto_nav = 0U;
  Mec_Inv(s_geom, &s_body, &s_wheel);
  Mission_TimeoutStart(TO_GOTO, MISSION_LIMIT_GOTO_MS); /* 开 GOTO 超时 */
  motion_start(MOTION_GOTO);
  return 0U;
#endif
}

void Mission_MotionNudge(float dx, float dy, float dyaw)
{
  if (s_geom == 0)
  {
    return;
  }

  dx *= MISSION_NUDGE_GAIN;
  dy *= MISSION_NUDGE_GAIN;
  dyaw *= MISSION_NUDGE_GAIN;
  dx = clampf(dx, -MISSION_NUDGE_MAX_XY_M, MISSION_NUDGE_MAX_XY_M);
  dy = clampf(dy, -MISSION_NUDGE_MAX_XY_M, MISSION_NUDGE_MAX_XY_M);
  dyaw = clampf(dyaw, -MISSION_NUDGE_MAX_YAW_RAD, MISSION_NUDGE_MAX_YAW_RAD);

  s_body.x = dx;
  s_body.y = dy;
  s_body.yaw = dyaw;
  s_goto_nav = 0U;
  Mec_Inv(s_geom, &s_body, &s_wheel);
  motion_start(MOTION_NUDGE);
}

void Mission_MotionPoll(void)
{
  odom_refresh_pose();

#if MISSION_USE_NAV
  if (s_motion_busy != 0U && s_motion == MOTION_GOTO && s_goto_nav != 0U)
  {
    /* TIM6 50ms 置位；算控只写速度目标，发总线在 Actuator_Poll */
    if (CtrlTick_Due() != 0U)
    {
      nav_pose_t pose;
      nav_twist_t body;

      pose.x = s_odom.x;
      pose.y = s_odom.y;
      pose.yaw = s_odom.yaw;
      Nav_SpinOnce(&pose, &body);
      Actuator_WheelVel(s_geom, body.vx, body.vy, body.omega);
      if (PoseLink_IsFresh(HAL_GetTick(), MISSION_POSE_MAX_AGE_MS) != 0U)
      {
        odom_refresh_pose(); /* 外部姿态为准，丢弃 Nav 开环积分 */
      }
      else
      {
        s_odom.x = pose.x; /* 无姿态（自检/未接 F3）：保留开环积分 */
        s_odom.y = pose.y;
      }
      Mission_TimeoutAct(TO_NO_MOVE, TO_ACT_RESET);
      if (Nav_IsArrived() != 0U)
      {
        Actuator_WheelHold();
        Mission_MotionOnDone();
      }
    }
    return;
  }
#endif

  if (s_motion_busy != 0U && Actuator_WheelIsDone() != 0U)
  {
    Mission_MotionOnDone();
  }
}
