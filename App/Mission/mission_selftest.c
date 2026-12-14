/**
 * @file mission_selftest.c
 * @brief 整场状态机离线自检：固定输入跑完两批，验证状态迁移/超时/任务码
 *
 * 不需要电机、舵机、视觉、按键、OLED/LCD；只用 USART1 打印。
 * 固定输入：
 *   - 启动：Mission_StartBtn_Notify（代替 PA0 EXTI）
 *   - 视觉：ALIGN_* 阶段每拍注入 (0,0,0) → 一次对准成功
 *   - 任务码：READ_QR 阶段注入 MISSION_FAKE_TASK_STR
 * 运动：MISSION_USE_NAV=1 时 GOTO 由 Nav 开环积分判定到位，不依赖轮子；
 *       ACTUATOR_ZDT_VEL=0 时不发总线。
 *
 * 打开：mission_selftest.h 的 MISSION_SELFTEST 置 1；烧录后看 COM10 [mst] 行。
 */
#include "mission_selftest.h"

#if MISSION_SELFTEST

#include "dbg.h"
#include "main.h"
#include "mission.h"

/** 整场虚拟跑完的上限（ms）；正常约 20–35 s */
#define MST_LIMIT_MS 60000U
/** 轮询间隔（ms）；Nav 控制仍按 TIM6 50 ms 节拍 */
#define MST_POLL_MS 1U
/** 注入的任务码（与 mission_cfg 的 MISSION_FAKE_TASK_STR 相同） */
#define MST_TASK_STR "452+321+254+312"

/** 1=当前在某个 ALIGN 状态 */
static uint8_t is_align_state(mission_state_t st)
{
  return (st == ST_ALIGN_QR || st == ST_ALIGN_RAW || st == ST_ALIGN_PLACE) ? 1U : 0U;
}

void Mission_Selftest_Run(void)
{
  uint32_t t0;
  mission_state_t last;
  uint8_t done = 0U;
  const mission_taskcode_t *task;

  DBG_Print("[mst] mission selftest\r\n");

  Mission_Init();
  last = Mission_GetState();
  Mission_StartBtn_Notify(); /* 代替 PA0 EXTI */
  t0 = HAL_GetTick();

  while ((HAL_GetTick() - t0) < MST_LIMIT_MS)
  {
    mission_state_t st;

    Mission_MotionPoll();
    Mission_TimeoutPoll();
    Mission_Step();
    st = Mission_GetState();

    if (st != last)
    {
      DBG_Printf("[mst] %d -> %d (fault=%d)\r\n", (int)last, (int)st,
                 (int)Mission_GetFault());
      last = st;
    }
    if (is_align_state(st) != 0U)
    {
      Mission_SetVision(0.0f, 0.0f, 0.0f);
    }
    if (st == ST_READ_QR)
    {
      Mission_SetTaskString(MST_TASK_STR);
    }
    if (st == ST_DONE)
    {
      done = 1U;
      break;
    }
    if (st == ST_FAULT)
    {
      break;
    }
    HAL_Delay(MST_POLL_MS);
  }

  task = Mission_GetTask();
  DBG_Printf("[mst] state=%d fault=%d task=%u elapsed=%lums %s\r\n",
             (int)Mission_GetState(), (int)Mission_GetFault(),
             (unsigned)task->ok, (unsigned long)(HAL_GetTick() - t0),
             (done != 0U && Mission_GetFault() == FAULT_NONE && task->ok != 0U) ? "PASS"
                                                                              : "FAIL");
}

#else /* MISSION_SELFTEST == 0 */

void Mission_Selftest_Run(void)
{
  /* 生产构建不跑整场自检 */
}

#endif /* MISSION_SELFTEST */
