/**
 * @file mission.c
 * @brief 底盘主控整场任务状态机
 *
 * 依赖：
 *   mission_cfg      参数
 *   mission_motion   超时三函数 + GOTO/NUDGE
 *   mission_waypoints 点表
 *   mission_taskcode 二维码解析
 *
 * 数据入口（由 main / 通讯填充）：
 *   Mission_SetVision / Mission_SetTaskString
 *   一键启动：PA0 EXTI → Mission_StartBtn_Notify
 *
 * H723 迁移：OLED（P6）/LCD（P7）未移植，显示调用由 MISSION_USE_DISPLAY=0 编译掉；
 * 状态语义、超时优先级、任务参数与 F407 完全一致。
 */
#include "mission.h"

#include "mission_cfg.h"
#include "mission_motion.h"
#include "mission_taskcode.h"
#include "mission_waypoints.h"

#include "actuator.h"
#include "dbg.h"
#include "main.h"
#include "zdt_cmd.h"

#if MISSION_USE_DISPLAY
#include "lcd.h"
#include "OLED.h"
#endif

#include <string.h>

/* ---- 麦轮几何（来自 mission_cfg.h，供 Mec_Inv） ---- */
static mec_t g_mec = {
    .R = MISSION_WHEEL_R_M, /* 轮半径 (m) */
    .lx = MISSION_LX_M,     /* 前后半轴距 (m) */
    .ly = MISSION_LY_M,     /* 左右半轴距 (m) */
};

/* ---- 流程上下文（当前批、放置阶段、粗加工再抓标志） ---- */
static mission_state_t g_state = ST_IDLE;    /* 当前阶段；Mission_Step 的 switch 主轴 */
static mission_fault_t g_fault = FAULT_NONE; /* 最近一次故障码；进 ST_FAULT 时有效 */
static uint8_t g_batch = 1U;   /* 当前批号 1 或 2：选 g_task.b1/b2，决定何时回家 */
static uint8_t g_item = 0U;    /* 固定 0：整批一次抓放，暂不按件循环 */
static uint8_t g_phase = 0U;   /* 0=放到粗加工；1=放到存放；只影响 GOTO_PLACE */
static uint8_t g_rough_pick;   /* 0=下一次抓在原料；1=三件已在粗加工，下一次抓在粗加工 */

/* ---- 视觉偏差缓存（蓝牙 SetVision 写入，ALIGN_* 消费） ---- */
static float g_vis_dx;         /* 车体系 X 偏差 (m)，正负随视觉约定 */
static float g_vis_dy;         /* 车体系 Y 偏差 (m) */
static float g_vis_dyaw;       /* 航向偏差 (rad) */
static uint8_t g_vis_fresh;    /* 1=有一帧新偏差未用；ALIGN 读后清 0 */
static uint8_t g_align_retry;  /* 本段已 Nudge 次数；≥ MAX_RETRY → FAULT_ALIGN_TIMEOUT */

/* ---- 任务码 ---- */
static mission_taskcode_t g_task;      /* 解析后的整场任务；颜色/环序暂仅存储，不驱动抓放 */
static char g_task_pending[32];        /* SetTaskString 写入的原文，READ_QR 再 Parse */
static uint8_t g_task_pending_fresh;   /* 1=有新字符串待解析 */
static volatile uint8_t g_start_btn_flag; /* EXTI 置 1；StartBtn_Pressed 读后清 0 */

/* ---- 夹爪忙闲（完成由 Actuator_ArmIsDone 报告） ---- */
static uint8_t s_arm_busy; /* 1=抓/放进行中；arm_done 清 0 */

#if MISSION_USE_DISPLAY || MISSION_DEBUG
/** 状态短名（OLED 第 1 行 / 串口调试）；下标 = mission_state_t */
static const char *const s_state_name[ST_FAULT + 1U] = {
    "IDLE",      "GOTO_QR",   "ALIGN_QR",    "READ_QR",     "GOTO_RAW",
    "ALIGN_RAW", "GRAB",      "GOTO_PLACE",  "ALIGN_PLACE", "PLACE",
    "BATCH_NEXT", "GOTO_HOME", "DONE",       "FAULT",
};
#endif

/** 超时 → 故障码（数组顺序即优先级：GOTO → ALIGN → ARM → NO_MOVE） */
static const struct {
  mission_timeout_id_t id;
  mission_fault_t fault;
} s_timeout_fault[] = {
    {TO_GOTO, FAULT_GOTO_TIMEOUT},
    {TO_ALIGN, FAULT_ALIGN_TIMEOUT},
    {TO_ARM, FAULT_ARM_TIMEOUT},
    {TO_NO_MOVE, FAULT_NO_MOVE},
};

static uint8_t StartBtn_Pressed(void);
static void enter_fault(mission_fault_t f);
static void begin_goto(void);
static void begin_align(void);
static void begin_arm_grab(void);
static void begin_arm_place(void);
static void align_step(mission_state_t next_state);
static uint8_t Chassis_Arrived_Simple(void);
static uint8_t Vision_AlignOk(void);
static void Vision_Request(void);
static void Batch_Advance(void);
static uint8_t arm_done(void);
static void fault_oled(void);
#if MISSION_USE_DISPLAY
static void show_state(mission_state_t st);
#endif
static void mission_on_state_change(void);

/** mission_state_t → WPCTX_*（二者枚举值必须保持一致） */
static mission_wp_ctx_t state_to_wpctx(mission_state_t st)
{
  return (mission_wp_ctx_t)st;
}

/** OLED 第 1 行显示状态短名（16 字符）；FAULT 走 fault_oled */
#if MISSION_USE_DISPLAY
static void show_state(mission_state_t st)
{
  char line[17];
  const char *name;
  uint8_t i;

  if (st == ST_FAULT)
  {
    fault_oled();
    return;
  }
  name = ((uint32_t)st < (uint32_t)ST_FAULT) ? s_state_name[st] : "UNKNOWN";

  for (i = 0; i < 16U; i++)
  {
    line[i] = ' ';
  }
  line[16] = '\0';
  for (i = 0; name[i] != '\0' && i < 16U; i++)
  {
    line[i] = name[i];
  }
  OLED_ShowString(1, 1, line);
}
#endif /* MISSION_USE_DISPLAY */

/** 状态变化：OLED（若移植）+ USART1 调试（默认开，OLED 不做后靠它看流程） */
static void mission_on_state_change(void)
{
  static uint8_t s_last = 0xFFU;
  uint8_t cur = (uint8_t)g_state;

  if (cur == s_last)
  {
    return;
  }
  s_last = cur;

#if MISSION_USE_DISPLAY
  show_state(g_state);
#endif
#if MISSION_DEBUG
  DBG_Printf("[ms] state=%s fault=%d\r\n",
             ((uint32_t)g_state <= (uint32_t)ST_FAULT) ? s_state_name[g_state] : "?",
             (int)g_fault);
#endif
}

void Mission_Init(void)
{
  g_state = ST_IDLE; /* 启停区等待一键启动 */
  g_fault = FAULT_NONE;
  g_batch = 1U;
  g_item = 0U;
  g_phase = 0U;
  g_rough_pick = 0U;
  g_vis_fresh = 0U;
  g_vis_dx = 0.0f;
  g_vis_dy = 0.0f;
  g_vis_dyaw = 0.0f;
  g_align_retry = 0U;
  g_task_pending_fresh = 0U;
  g_task_pending[0] = '\0';
  memset(&g_task, 0, sizeof(g_task));
  g_start_btn_flag = 0U;
  s_arm_busy = 0U;

  Mission_MotionInit(&g_mec); /* 内含 TimeoutClearAll */
  Mission_TimeoutStart(TO_NO_MOVE, MISSION_LIMIT_NO_MOVE_MS); /* 开无移动超时 */
}

void Mission_SetVision(float dx, float dy, float dyaw)
{
  g_vis_dx = dx;
  g_vis_dy = dy;
  g_vis_dyaw = dyaw;
  g_vis_fresh = 1U;
}

void Mission_SetTaskString(const char *s)
{
  if (s == 0)
  {
    return;
  }
  strncpy(g_task_pending, s, sizeof(g_task_pending) - 1U);
  g_task_pending[sizeof(g_task_pending) - 1U] = '\0';
  g_task_pending_fresh = 1U;
}

void Mission_StartBtn_Notify(void)
{
  g_start_btn_flag = 1U;
}

mission_state_t Mission_GetState(void)
{
  return g_state;
}

mission_fault_t Mission_GetFault(void)
{
  return g_fault;
}

const char *Mission_StateName(void)
{
  return ((uint32_t)g_state <= (uint32_t)ST_FAULT) ? s_state_name[g_state] : "?";
}

/**
 * @brief 急停：立即停底盘、进 FAULT，等串口 r 或按钮重新 Init。
 * @note 若正处于 Actuator_Grab/视觉请求的 500 ms 占位延时里，最迟延后 500 ms 生效。
 */
void Mission_EStop(void)
{
  g_fault = FAULT_ESTOP;
  g_state = ST_FAULT;
  g_start_btn_flag = 0U;
  g_vis_fresh = 0U;
  s_arm_busy = 0U;

  Mission_MotionHold(); /* Nav_Stop + Actuator_WheelHold（有总线时发 0 速） */
  Mission_TimeoutAct(TO_GOTO, TO_ACT_STOP);
  Mission_TimeoutAct(TO_ALIGN, TO_ACT_STOP);
  Mission_TimeoutAct(TO_ARM, TO_ACT_STOP);
  Mission_TimeoutAct(TO_NO_MOVE, TO_ACT_STOP);
  fault_oled();
}

/**
 * @brief 急停后/调试停车：回 IDLE 但不重置位姿（区别于 Mission_Init 会回 HOME）。
 */
void Mission_AbortToIdle(void)
{
  g_state = ST_IDLE;
  g_fault = FAULT_NONE;
  g_start_btn_flag = 0U;
  g_vis_fresh = 0U;
  s_arm_busy = 0U;

  Mission_MotionHold();
  Mission_TimeoutAct(TO_GOTO, TO_ACT_STOP);
  Mission_TimeoutAct(TO_ALIGN, TO_ACT_STOP);
  Mission_TimeoutAct(TO_ARM, TO_ACT_STOP);
}

void Mission_CommPoll(void)
{
  zdt_poll_rx();
  Actuator_Poll();
  Mission_MotionPoll();
  Mission_TimeoutPoll(); /* 轮询各超时通道，超时只置 flag */

  {
    zdt_async_evt_t ev;
    uint8_t ev_addr;
    uint8_t ev_func;

    /* 事件暂空转：完成只走 Actuator_*IsDone，禁止在此直接 OnDone */
    while (zdt_pop_event(&ev, &ev_addr, &ev_func) != 0)
    {
      (void)ev;
      (void)ev_addr;
      (void)ev_func;
    }
  }
}

static void enter_fault(mission_fault_t f)
{
  g_fault = f;
  g_state = ST_FAULT; /* 故障/超时 */
  Mission_MotionHold();
  Mission_TimeoutAct(TO_GOTO, TO_ACT_STOP);  /* 关 GOTO */
  Mission_TimeoutAct(TO_ALIGN, TO_ACT_STOP); /* 关 ALIGN */
  Mission_TimeoutAct(TO_ARM, TO_ACT_STOP);   /* 关 ARM（不停 NO_MOVE） */
  fault_oled();
}

static void fault_oled(void)
{
#if MISSION_USE_DISPLAY
  char line[17] = "FAULT           ";

  line[6] = (char)('0' + (int)g_fault);
  OLED_ShowString(1, 1, line);
#endif
}

static void begin_goto(void)
{
  /* 整批一次抓放，环号固定中心 2，不按件偏 Y */
  mission_pose_t tgt =
      Mission_ResolveGoto(state_to_wpctx(g_state), g_batch, g_item, g_phase, 2U, g_rough_pick);

  Mission_TimeoutAct(TO_ALIGN, TO_ACT_STOP); /* 关 ALIGN */
  Mission_TimeoutAct(TO_ARM, TO_ACT_STOP);   /* 关 ARM */

  if (Mission_MotionGotoAbs(&tgt) != 0U)
  {
    enter_fault(FAULT_BAD_WAYPOINT);
    return;
  }
  Mission_TimeoutAct(TO_NO_MOVE, TO_ACT_RESET); /* 喂狗 */
}

static void begin_align(void)
{
  g_align_retry = 0U;
  g_vis_fresh = 0U;
  Mission_TimeoutAct(TO_GOTO, TO_ACT_STOP);               /* 关 GOTO */
  Mission_TimeoutStart(TO_ALIGN, MISSION_LIMIT_ALIGN_MS); /* 开 ALIGN */
  Mission_TimeoutAct(TO_NO_MOVE, TO_ACT_RESET);           /* 喂狗 */
  Vision_Request();
}

static void begin_arm_grab(void)
{
  s_arm_busy = 1U;
  Mission_TimeoutAct(TO_ALIGN, TO_ACT_STOP);          /* 关 ALIGN */
  Mission_TimeoutStart(TO_ARM, MISSION_LIMIT_ARM_MS); /* 开 ARM */
  Mission_TimeoutAct(TO_NO_MOVE, TO_ACT_RESET);       /* 喂狗 */
  Actuator_Grab();
}

static void begin_arm_place(void)
{
  s_arm_busy = 1U;
  Mission_TimeoutAct(TO_ALIGN, TO_ACT_STOP);          /* 关 ALIGN */
  Mission_TimeoutStart(TO_ARM, MISSION_LIMIT_ARM_MS); /* 开 ARM */
  Mission_TimeoutAct(TO_NO_MOVE, TO_ACT_RESET);       /* 喂狗 */
  Actuator_Place();
}

static uint8_t arm_done(void)
{
  if (s_arm_busy == 0U)
  {
    return 1U;
  }
  if (Actuator_ArmIsDone() != 0U)
  {
    s_arm_busy = 0U;
    Mission_TimeoutAct(TO_ARM, TO_ACT_STOP);      /* 关 ARM */
    Mission_TimeoutAct(TO_NO_MOVE, TO_ACT_RESET); /* 喂狗 */
    return 1U;
  }
  /* 夹爪等待期间喂狗，避免误判无移动 */
  Mission_TimeoutAct(TO_NO_MOVE, TO_ACT_RESET);
  return 0U;
}

static uint8_t StartBtn_Pressed(void)
{
  if (g_start_btn_flag != 0U)
  {
    g_start_btn_flag = 0U;
    return 1U;
  }
#if MISSION_FAKE_IO
  /* 无按键时由 Actuator 假函数给一次启动（仅联调） */
  return Actuator_StartPressed();
#else
  /* H723：PA0 EXTI（P5）接好前不自动启动 */
  return 0U;
#endif
}

static uint8_t Chassis_Arrived_Simple(void)
{
  return (Mission_MotionBusy() == 0U) ? 1U : 0U;
}

static uint8_t Vision_AlignOk(void)
{
  float ax = (g_vis_dx < 0.0f) ? -g_vis_dx : g_vis_dx;
  float ay = (g_vis_dy < 0.0f) ? -g_vis_dy : g_vis_dy;
  float aw = (g_vis_dyaw < 0.0f) ? -g_vis_dyaw : g_vis_dyaw;

  return (ax <= MISSION_ALIGN_EPS_XY_M && ay <= MISSION_ALIGN_EPS_XY_M &&
          aw <= MISSION_ALIGN_EPS_YAW_RAD)
             ? 1U
             : 0U;
}

static void Vision_Request(void)
{
  /* TODO(P9/P8): 通知视觉当前模式 */
  HAL_Delay(MISSION_STUB_DELAY_MS);
#if MISSION_FAKE_IO
  /* 联调：走 SetVision 正常路径，偏差 0 使 AlignOk 一次通过 */
  Mission_SetVision(0.0f, 0.0f, 0.0f);
#endif
}

/**
 * ALIGN_QR / ALIGN_RAW / ALIGN_PLACE 共用一步：
 * 视觉帧 → 对准成功进下一态，或 Nudge 重试，次数用尽进 FAULT。
 * @param next_state 对准成功后的状态（ST_READ_QR / ST_GRAB / ST_PLACE）
 */
static void align_step(mission_state_t next_state)
{
  if (Mission_MotionBusy() != 0U)
  {
    return;
  }
  if (g_vis_fresh == 0U)
  {
    return;
  }
  g_vis_fresh = 0U;

  if (Vision_AlignOk() != 0U)
  {
    Mission_TimeoutAct(TO_ALIGN, TO_ACT_STOP); /* 关 ALIGN */
    g_state = next_state;
    if (next_state == ST_READ_QR)
    {
      Mission_TimeoutStart(TO_ALIGN, MISSION_LIMIT_ALIGN_MS); /* 读码再开 ALIGN */
#if MISSION_FAKE_IO
      /* 联调：走 SetTaskString → READ_QR Parse 正常路径 */
      Mission_SetTaskString(MISSION_FAKE_TASK_STR);
#endif
    }
    else if (next_state == ST_GRAB)
    {
      begin_arm_grab();
    }
    else
    {
      begin_arm_place();
    }
    return;
  }

  if (g_align_retry >= MISSION_ALIGN_MAX_RETRY)
  {
    enter_fault(FAULT_ALIGN_TIMEOUT); /* 对准次数用尽 */
    return;
  }
  g_align_retry++;
  Mission_MotionNudge(g_vis_dx, g_vis_dy, g_vis_dyaw);
}

static void Batch_Advance(void)
{
  g_item = 0U; /* 整批一次抓放，不按件推进 */

  if (g_phase == 0U)
  {
    /* 刚放完粗加工：置位后仍走 GOTO_RAW，航点改为粗加工中心 */
    g_rough_pick = 1U;
    g_phase = 1U;
    g_state = ST_GOTO_RAW;
    return;
  }

  /* 刚放完存放区 */
  g_rough_pick = 0U;
  if (g_batch == 1U)
  {
    g_batch = 2U;
    g_phase = 0U;
    g_state = ST_GOTO_RAW; /* 第二批：回原料再装车 */
    return;
  }

  g_state = ST_GOTO_HOME; /* 两批都完：回启停区 */
}

/**
 * @brief 任务状态机单步（主循环调用）
 *
 * 先统一查超时 flag（非 IDLE/DONE/FAULT），再按 g_state 推进。
 * 典型链：IDLE→GOTO_QR→ALIGN→READ→GOTO_RAW→…→GOTO_HOME→DONE
 */
void Mission_Step(void)
{
  uint8_t i;

  mission_on_state_change();

  /* 待机/结束/故障 不根据超时 flag 进 FAULT */
  if (g_state != ST_IDLE && g_state != ST_DONE && g_state != ST_FAULT)
  {
    /* 优先级与 F407 一致：GOTO → ALIGN → ARM → NO_MOVE */
    for (i = 0U; i < (uint8_t)(sizeof(s_timeout_fault) / sizeof(s_timeout_fault[0])); i++)
    {
      if (Mission_TimeoutFlag(s_timeout_fault[i].id) != 0U)
      {
        enter_fault(s_timeout_fault[i].fault);
        return;
      }
    }
  }

  switch (g_state)
  {
  case ST_IDLE: /* 启停区待机：等启动；下一态 ST_GOTO_QR */
    if (StartBtn_Pressed() != 0U)
    {
      g_batch = 1U;      /* 从第一批开始 */
      g_item = 0U;       /* 整批一次，不按件 */
      g_phase = 0U;      /* 先放到粗加工 */
      g_rough_pick = 0U; /* 下一次抓在原料 */
      g_fault = FAULT_NONE; /* 清故障码 */
      Mission_OdomReset();
      Mission_TimeoutStart(TO_NO_MOVE, MISSION_LIMIT_NO_MOVE_MS); /* 开无移动超时 */
      g_state = ST_GOTO_QR; /* 开环前往二维码板 */
      begin_goto();
    }
    break;

  case ST_GOTO_QR: /* 开环到码板前：到点 → ST_ALIGN_QR */
    if (Chassis_Arrived_Simple() != 0U)
    {
      Mission_TimeoutAct(TO_GOTO, TO_ACT_STOP); /* 关 GOTO */
      Mission_MotionHold();
      g_state = ST_ALIGN_QR; /* 视觉微调对准二维码 */
      begin_align();
    }
    break;

  case ST_ALIGN_QR: /* 视觉对准码板：成功 → ST_READ_QR */
    align_step(ST_READ_QR);
    break;

  case ST_READ_QR: /* 等任务码：解析入 g_task → ST_GOTO_RAW */
    Mission_TimeoutAct(TO_NO_MOVE, TO_ACT_RESET); /* 喂狗 */
    if (g_task_pending_fresh != 0U)
    {
      g_task_pending_fresh = 0U;
      if (Mission_TaskParse(g_task_pending, &g_task) != 0U)
      {
        Mission_TaskShow(&g_task); /* TFT：14mm 大数字原文，占 y0..215 */
#if MISSION_USE_DISPLAY
        /* b1/b2 用 ASCII 行 8/9（y224..287），在大数字下方；先清这条带子 */
        LCD_Fill(0U, (uint16_t)(7U * LCD_FONT_DRAW_H), (uint16_t)(LCD_W - 1U),
                 (uint16_t)(9U * LCD_FONT_DRAW_H - 1U), LCD_WHITE); /* 白底 */
        LCD_ShowBig(8U, 1U);
#endif
        Mission_TimeoutAct(TO_ALIGN, TO_ACT_STOP); /* 关 ALIGN */
        g_state = ST_GOTO_RAW; /* 前往原料区（转盘） */
        begin_goto();
      }
      else
      {
        enter_fault(FAULT_OTHER); /* 任务码格式非法 */
      }
    }
    break;

  case ST_GOTO_RAW: /* 开环到原料区：到点 → ST_ALIGN_RAW */
    if (Chassis_Arrived_Simple() != 0U)
    {
      Mission_TimeoutAct(TO_GOTO, TO_ACT_STOP); /* 关 GOTO */
      Mission_MotionHold();
      g_state = ST_ALIGN_RAW; /* 视觉微调抓取位 */
      begin_align();
    }
    break;

  case ST_ALIGN_RAW: /* 视觉对准抓取位：成功 → ST_GRAB */
    align_step(ST_GRAB);
    break;

  case ST_GRAB: /* 夹爪抓取 HOLD：完成 → ST_GOTO_PLACE */
    if (arm_done() != 0U)
    {
      g_state = ST_GOTO_PLACE; /* 前往粗加工/暂存放置点 */
      begin_goto();
    }
    break;

  case ST_GOTO_PLACE: /* 开环到放置点：到点 → ST_ALIGN_PLACE */
    if (Chassis_Arrived_Simple() != 0U)
    {
      Mission_TimeoutAct(TO_GOTO, TO_ACT_STOP); /* 关 GOTO */
      Mission_MotionHold();
      g_state = ST_ALIGN_PLACE; /* 视觉微调圆环 */
      begin_align();
    }
    break;

  case ST_ALIGN_PLACE: /* 视觉对准圆环：成功 → ST_PLACE */
    align_step(ST_PLACE);
    break;

  case ST_PLACE: /* 夹爪放置 HOLD：完成 → ST_BATCH_NEXT */
    if (arm_done() != 0U)
    {
      g_state = ST_BATCH_NEXT; /* 粗加工放完再抓，或存放放完翻批/回家 */
    }
    break;

  case ST_BATCH_NEXT: /* 推进阶段/批：→ ST_GOTO_RAW 或 ST_GOTO_HOME */
    Batch_Advance();
    if (g_state == ST_GOTO_RAW || /* 再抓：原料或粗加工，由 g_rough_pick 选点 */
        g_state == ST_GOTO_HOME)  /* 两批完：回家 */
    {
      begin_goto();
    }
    break;

  case ST_GOTO_HOME: /* 开环回启停区：到点 → ST_DONE */
    if (Chassis_Arrived_Simple() != 0U)
    {
      Mission_TimeoutAct(TO_GOTO, TO_ACT_STOP);    /* 关 GOTO */
      Mission_MotionHold();
      Mission_TimeoutAct(TO_NO_MOVE, TO_ACT_STOP); /* 关无移动 */
      g_state = ST_DONE; /* 本轮结束 */
    }
    break;

  case ST_DONE: /* 本轮正常结束：空转等待 */
    break;

  case ST_FAULT: /* 故障/超时停机：再启动 → Init 回 IDLE */
    Mission_MotionHold();
    if (StartBtn_Pressed() != 0U)
    {
      Mission_Init();
    }
    break;

  default:
    enter_fault(FAULT_OTHER);
    break;
  }
}

const mission_taskcode_t *Mission_GetTask(void)
{
  return &g_task;
}
