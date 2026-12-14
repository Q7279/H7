/**
 * @file mission_demo.c
 * @brief 开环整场流程调试（只喂输入，不碰状态机内部）
 *
 * 注入规则：
 *   ALIGN_* 状态 → Mission_SetVision(0,0,0)（偏差 0，AlignOk 直接通过，不做 Nudge）
 *   READ_QR   → Mission_SetTaskString(MISSION_FAKE_TASK_STR)
 *   FAULT/DONE → 自动停喂
 */
#include "mission_demo.h"

#include "dbg.h"
#include "mission.h"
#include "mission_cfg.h"

static uint8_t s_active;

uint8_t Mission_DemoActive(void)
{
  return s_active;
}

void Mission_DemoStart(void)
{
  Mission_Init();
  Mission_StartBtn_Notify();
  s_active = 1U;
  DBG_Print("[demo] start: open-loop flow, fake vision/task\r\n");
}

void Mission_DemoStop(void)
{
  if (s_active != 0U)
  {
    DBG_Print("[demo] stop\r\n");
  }
  s_active = 0U;
}

void Mission_DemoPoll(void)
{
  mission_state_t st;

  if (s_active == 0U)
  {
    return;
  }
  st = Mission_GetState();

  if (st == ST_ALIGN_QR || st == ST_ALIGN_RAW || st == ST_ALIGN_PLACE)
  {
    Mission_SetVision(0.0f, 0.0f, 0.0f);
  }
  else if (st == ST_READ_QR)
  {
    Mission_SetTaskString(MISSION_FAKE_TASK_STR);
  }
  else if (st == ST_FAULT || st == ST_DONE)
  {
    s_active = 0U;
    DBG_Printf("[demo] end st=%s fault=%d\r\n", Mission_StateName(),
               (int)Mission_GetFault());
  }
}
