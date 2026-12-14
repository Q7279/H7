/**
 * @file mission_waypoints.h
 * @brief 场地站点表 + 按流程上下文解析 GOTO 目标
 *
 * 坐标：场地左下角为原点，X 向右，Y 向上，单位 m（与 Nav 禁区同一世界系）。
 * 原图：ToolChain/rule_field_2027.png（2400×2400，十字走廊 400，方障 450）。
 * 改场地：主要改 mission_waypoints.c 的 MISSION_WP[]；表内每行一条站点。
 * 与 F407 一致：位姿语义、上下文枚举顺序、GOTO_RAW 的 rough_pick 分支不变。
 */
#ifndef MISSION_WAYPOINTS_H
#define MISSION_WAYPOINTS_H

#include <stdint.h>

/** 平面位姿：x/y(m)，yaw(rad)；valid=0 表示不可作目标（→ FAULT_BAD_WAYPOINT） */
typedef struct {
  float x;       /* 世界系 X (m) */
  float y;       /* 世界系 Y (m) */
  float yaw;     /* 航向 (rad)，逆时针为正 */
  uint8_t valid; /* 1=可作 Goto 目标；0=无效 */
} mission_pose_t;

/** 地图基准点 ID（MISSION_WP[] 下标，不是业务点） */
typedef enum {
  WP_HOME = 0,    /* 启停区1（右上）：发车原点 / ST_GOTO_HOME 终点 */
  WP_QR,          /* 二维码板前方停靠（右走廊）：ST_GOTO_QR 目标 */
  WP_RAW,         /* 原料区抓取位（上走廊）：GOTO_RAW 且 rough_pick=0 */
  WP_PLACE_ROUGH, /* 粗加工中心（下走廊）：phase=0 放置；rough_pick=1 时再抓 */
  WP_PLACE_TEMP,  /* 暂存区中心（左走廊）：phase=1 放置基准 */
  WP_COUNT        /* 表长度（不是业务点） */
} mission_wp_id_t;

/** 查表上下文：与 mission_state_t 同值，避免 waypoints 依赖 mission.h */
typedef enum {
  WPCTX_IDLE = 0,    /* 对应 ST_IDLE：不查点 */
  WPCTX_GOTO_QR,     /* 对应 ST_GOTO_QR → WP_QR */
  WPCTX_ALIGN_QR,    /* 对应 ST_ALIGN_QR：不查点 */
  WPCTX_READ_QR,     /* 对应 ST_READ_QR：不查点 */
  WPCTX_GOTO_RAW,    /* 对应 ST_GOTO_RAW：pick=0→WP_RAW，pick=1→WP_PLACE_ROUGH */
  WPCTX_ALIGN_RAW,   /* 对应 ST_ALIGN_RAW：不查点 */
  WPCTX_GRAB,        /* 对应 ST_GRAB：不查点 */
  WPCTX_GOTO_PLACE,  /* 对应 ST_GOTO_PLACE → 粗加工/暂存 + 环偏移 */
  WPCTX_ALIGN_PLACE, /* 对应 ST_ALIGN_PLACE：不查点 */
  WPCTX_PLACE,       /* 对应 ST_PLACE：不查点 */
  WPCTX_BATCH_NEXT,  /* 对应 ST_BATCH_NEXT：不查点 */
  WPCTX_GOTO_HOME,   /* 对应 ST_GOTO_HOME → WP_HOME */
  WPCTX_DONE,        /* 对应 ST_DONE：不查点 */
  WPCTX_FAULT        /* 对应 ST_FAULT：不查点 */
} mission_wp_ctx_t;

/** 只读站点表，定义在 mission_waypoints.c */
extern const mission_pose_t MISSION_WP[WP_COUNT];

/**
 * 由状态/批次/件号/阶段/环号解析世界系目标
 * @param ctx        当前状态对应的 WPCTX_*
 * @param batch      1 或 2（预留，当前不影响坐标）
 * @param item       0..2 当前件（预留，当前不影响坐标）
 * @param phase      0=粗加工，1=暂存（仅 GOTO_PLACE）
 * @param ring       1..3 圆环序号；非法按中心环处理
 * @param rough_pick 0=GOTO_RAW 去原料；1=GOTO_RAW 去粗加工中心再抓
 * @return valid=0 表示非法上下文
 */
mission_pose_t Mission_ResolveGoto(mission_wp_ctx_t ctx, uint8_t batch, uint8_t item,
                                   uint8_t phase, uint8_t ring, uint8_t rough_pick);

#endif /* MISSION_WAYPOINTS_H */
