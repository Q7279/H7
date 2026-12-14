/**
 * @file app.c
 * @brief 应用初始化与主循环（Mission 状态机 + 自检；P11.1）
 */
#include "app.h"

#include "ctrl_tick.h"
#include "dbg.h"
#include "dbg_cmd.h"
#include "main.h"
#include "mission.h"
#include "mission_demo.h"
#include "mission_selftest.h"
#include "nav_selftest.h"
#include "pose_link.h"
#include "selftest.h"
#include "shijue.h"
#include "vision_link.h"
#include "zdt_bus_test.h"
#include "zdt_speed_test.h"

/** CN4 视觉串口回调：任务码 / 视觉偏差 → Mission */
#if VISION_DEBUG
static void vision_task_cb(const char *task)
{
  DBG_Printf("[vis] T=%s\r\n", task);
  Mission_SetTaskString(task);
}

static void vision_offset_cb(float dx, float dy, float dyaw)
{
  DBG_Printf("[vis] V dx=%dmm dy=%dmm dyaw=%dmrad\r\n", (int)(dx * 1000.0f),
             (int)(dy * 1000.0f), (int)(dyaw * 1000.0f));
  Mission_SetVision(dx, dy, dyaw);
}
#else
#define vision_task_cb Mission_SetTaskString
#define vision_offset_cb Mission_SetVision
#endif

static const vision_link_handlers_t s_vision_handlers = {
    .on_task = vision_task_cb,
    .on_offset = vision_offset_cb,
    .on_target = Shijue_OnTarget,
};

void App_Init(void)
{
#if BOARD_SELFTEST
  Selftest_Init();
#endif
  DBG_Print("\r\nBOOT H723 550MHz\r\n");
  Mission_Init();
  DBG_Cmd_Init(); /* 无线串口命令：r/x/s/g/o */
  VisionLink_SetHandlers(&s_vision_handlers); /* 视觉串口 ← 任务码/偏差/目标 */
  Shijue_Init();                              /* 目标缓存清零 */
#if NAV_SELFTEST
  Nav_Selftest_Run(); /* 地图/路径离线自检（默认关） */
#endif
#if MISSION_SELFTEST
  Mission_Selftest_Run(); /* 整场状态机自检（固定输入，默认关） */
#endif
#if ZDT_BUS_TEST
  ZDT_BusScan_Run(); /* 4 地址版本探测（只读，不动电机） */
#if ZDT_BUS_MOVE_TEST
  ZDT_BusTest_Run(); /* 单电机动作测试（地址 2，60 RPM×2 s，会动电机） */
#endif
#endif
#if ZDT_SPEED_TEST
  ZDT_SpeedTest_Run(); /* 十组多机速度帧 + A4 读回（会动 A4） */
#endif
}

void App_Loop(void)
{
  /* CtrlTick 50 ms 由 Mission_MotionPoll 内的 Nav 消费，主循环不再读 */
  DBG_Cmd_Poll();     /* 无线命令优先：x 急停可最快生效 */
  Mission_DemoPoll(); /* 开环整场：按状态喂假视觉/假任务码 */
  VisionLink_Poll();  /* CN4 视觉：有完整帧则喂给 Mission */
  Mission_CommPoll(); /* 总线轮询 + 超时 + 底盘运动 */
  Mission_Step();

#if POSE_LINK_DEBUG
  {
    static uint32_t s_pose_print_ms;
    uint32_t now = HAL_GetTick();

    if ((now - s_pose_print_ms) >= 1000U)
    {
      uint32_t ok, bad;
      float x, y, w;

      s_pose_print_ms = now;
      PoseLink_GetStats(&ok, &bad);
      if ((PoseLink_IsFresh(now, 200U) != 0U) && (PoseLink_GetWorld(&x, &y, &w) != 0U))
      {
        DBG_Printf("[pose] x=%dmm y=%dmm yaw=%d ok=%lu bad=%lu\r\n", (int)(x * 1000.0f),
                   (int)(y * 1000.0f), (int)(w * 5729.578f), (unsigned long)ok,
                   (unsigned long)bad);
      }
      else
      {
        DBG_Printf("[pose] no fix ok=%lu bad=%lu\r\n", (unsigned long)ok,
                   (unsigned long)bad);
      }
    }
  }
#endif

#if BOARD_SELFTEST
  Selftest_Loop();
#endif
}
