/**
 * @file actuator.c
 * @brief 执行器：WheelVel 只 stash；Poll 优先 tx_only 发速，空闲读 0x36
 *
 * H723：ACTUATOR_ZDT_VEL 默认 0（USART2 未初始化，P2 暂停），
 *      速度只做逆解不落总线；P2 恢复后把 nav_cfg.h 的开关改 1。
 */
#include "actuator.h"

#include "usart.h"
#include "zdt_angle_poll.h"
#include "zdt_cmd.h"

#include <math.h>

uint8_t s_act_wheel_done = 1U;
uint8_t s_act_arm_done = 1U;

static const mec_t *s_geom;

static uint8_t s_dir_inv = (uint8_t)NAV_WHEEL_DIR_INV;

void Actuator_SetDirInv(uint8_t mask)
{
  s_dir_inv = (uint8_t)(mask & 0x0FU);
}

uint8_t Actuator_GetDirInv(void)
{
  return s_dir_inv;
}

#if ACTUATOR_ZDT_VEL
static uint8_t s_enabled;
static uint8_t s_need_en;
static uint8_t s_pending;
static uint8_t s_dir[4];
static uint16_t s_rpm[4];
static uint32_t s_tx_count;

static const uint8_t s_addrs[4] = {
    NAV_ADDR_LF, NAV_ADDR_RF, NAV_ADDR_LB, NAV_ADDR_RB
};

static void wheel_to_dir_rpm(float w_rad_s, uint8_t *dir, uint16_t *rpm)
{
  float r;

  if (w_rad_s < 0.0f)
  {
    *dir = 1U;
    r = -w_rad_s;
  }
  else
  {
    *dir = 0U;
    r = w_rad_s;
  }
  r = r * 60.0f / (2.0f * 3.14159265f);
  if (r > 3000.0f)
  {
    r = 3000.0f;
  }
  *rpm = (uint16_t)(r + 0.5f);
}

static void stash_wheels(const mec_wheel_t *w)
{
  float ws[4];
  uint8_t i;

  ws[0] = w->LF;
  ws[1] = w->RF;
  ws[2] = w->LB;
  ws[3] = w->RB;
  for (i = 0U; i < 4U; i++)
  {
    wheel_to_dir_rpm(ws[i], &s_dir[i], &s_rpm[i]);
    s_dir[i] = (uint8_t)(s_dir[i] ^ ((uint8_t)((s_dir_inv >> i) & 1U)));
  }
  s_pending = 1U;
  if (s_enabled == 0U)
  {
    s_need_en = 1U;
  }
}
#endif

void Actuator_WheelGoto(const mec_wheel_t *wheel)
{
  (void)wheel;
  s_act_wheel_done = 1U;
  HAL_Delay(MISSION_STUB_DELAY_MS);
}

void Actuator_WheelHold(void)
{
  s_act_wheel_done = 1U;
#if ACTUATOR_ZDT_VEL
  {
    mec_wheel_t z = {0.0f, 0.0f, 0.0f, 0.0f};

    stash_wheels(&z);
  }
#endif
}

uint8_t Actuator_WheelIsDone(void)
{
  return s_act_wheel_done;
}

void Actuator_WheelVel(const mec_t *geom, float vx, float vy, float omega)
{
  mec_wheel_t w;
  const mec_t *g = (geom != 0) ? geom : s_geom;

  if (g == 0)
  {
    return;
  }
  s_geom = g;
  Mec_InvVel(g, vx, vy, omega, &w);
  (void)Mec_ScaleWheelVel(&w, 20.0f);

#if ACTUATOR_ZDT_VEL
  stash_wheels(&w);
#else
  (void)w;
#endif
  s_act_wheel_done = 0U;
}

void Actuator_Grab(void)
{
  s_act_arm_done = 1U;   /* 机械臂动作已由 quanliucheng.c 全流程接管 */
}

void Actuator_Place(void)
{
  s_act_arm_done = 1U;   /* 机械臂动作已由 quanliucheng.c 全流程接管 */
}

uint8_t Actuator_ArmIsDone(void)
{
  return 1U;             /* 机械臂动作已由 quanliucheng.c 全流程接管 */
}

uint8_t Actuator_ArmFault(void)
{
  return 0U;
}

void Actuator_Poll(void)
{
#if ACTUATOR_ZDT_VEL
  /* 1) 速度优先：有 pending 且 TX 空闲则发，不等 ACK */
  if (s_pending != 0U && UART1_TxReady() != 0U)
  {
    if (s_need_en != 0U)
    {
      if (ZDT_MultiEnable4_Send(1U) == ZDT_OK)
      {
        s_need_en = 0U;
        s_enabled = 1U;
        s_tx_count++;
      }
      return;
    }
    /* 四轮同一帧下发；accel 档位取 NAV_VEL_ACCEL_EMM（默认 200≈330 rpm/s）。
     * 再提速看 nav_cfg.h 的注释：优先 24 V 母线，其次指令平滑/动态 accel；
     * 不要直接 255，轮子打滑会让里程计更不准。 */
    if (ZDT_MultiVel_EmmDiff_Send(s_addrs, s_dir, s_rpm,
                                  (uint8_t)NAV_VEL_ACCEL_EMM) == ZDT_OK)
    {
      s_pending = 0U;
      s_tx_count++;
    }
    return;
  }

  /* 2) 有空：推进四轮 0x36（默认关；会与速度/调试命令抢总线） */
#if ACTUATOR_ANGLE_POLL
  ZDT_AnglePoll_Step();
#endif
#else
  /* 总线未开（USART2 关）：只做逆解，不发命令 */
#endif

}

uint8_t Actuator_StartPressed(void)
{
  static uint8_t s_once = 1U;

  if (s_once != 0U)
  {
    s_once = 0U;
    HAL_Delay(MISSION_STUB_DELAY_MS);
    return 1U;
  }
  return 0U;
}
