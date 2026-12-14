/**
 * @file mission_waypoints.c
 * @brief 站点表：按 2027 初赛场地图尺寸填写；微调按实测改本文件
 */
#include "mission_waypoints.h"

/*
 * 坐标系：场地左下角为原点，X 向右，Y 向上，单位 m（与 nav_global.c 禁区一致）。
 * 场地 2400×2400 mm，十字走廊 400，四块方障 450。
 *
 * 区域（图面）：
 *   启停区1 右上 300×300 → 中心 (2.25, 2.25)  【默认 WP_HOME】
 *   启停区2 右下 300×300 → 中心 (2.25, 0.15)  【换边发车时改 HOME】
 *   二维码板 右边中部墙面 → 停靠右走廊 (2.10, 1.20)
 *   原料区   上边中部转盘 → 停靠上走廊 (1.20, 2.10)
 *   粗加工区 下边中部 580×150 → 停靠下走廊 (1.20, 0.30)
 *   暂存区   左边中部 150×580 → 停靠左走廊 (0.30, 1.20)
 *
 * yaw 暂全 0：当前 Nav GOTO 只做平移（omega≈0）；对准阶段再用视觉纠偏。
 * GOTO_RAW：rough_pick=0 → WP_RAW；=1 → WP_PLACE_ROUGH。
 * GOTO_PLACE：phase 选粗加工/暂存；环号 Y 偏见 s_ring_dy_m。
 */
const mission_pose_t MISSION_WP[WP_COUNT] = {
    /* WP_HOME        启停区1 中心（右上）；改启停区2 则用 {2.25f, 0.15f, 0.00f, 1U} */
    {2.25f, 2.25f, 0.00f, 1U},
    /* WP_QR          右边中部二维码板前方（右走廊内） */
    {2.10f, 1.20f, 0.00f, 1U},
    /* WP_RAW         上边中部原料转盘前方（上走廊内） */
    {1.20f, 2.10f, 0.00f, 1U},
    /* WP_PLACE_ROUGH 下边中部粗加工前方（下走廊内；环偏再 ±y） */
    {1.20f, 0.30f, 0.00f, 1U},
    /* WP_PLACE_TEMP  左边中部暂存前方（左走廊内；环偏再 ±y） */
    {0.30f, 1.20f, 0.00f, 1U},
};

/* 环号 → Y 偏 (m)：环1 负向 -0.08、环2 中心 0、环3 正向 +0.08。
 * 粗加工色环沿 X、暂存沿 Y；当前统一用 Y 偏，上场按区再分时改这里。 */
static const float s_ring_dy_m[3] = {-0.08f, 0.00f, 0.08f};

/* 放置区中心 + 环号 Y 偏；ring 非法按中心环处理（限幅只在这一处） */
static mission_pose_t place_with_ring(mission_wp_id_t base_id, uint8_t ring)
{
  mission_pose_t p = MISSION_WP[base_id];
  uint8_t idx = (ring >= 1U && ring <= 3U) ? (uint8_t)(ring - 1U) : 1U;

  p.y += s_ring_dy_m[idx];
  return p;
}

mission_pose_t Mission_ResolveGoto(mission_wp_ctx_t ctx, uint8_t batch, uint8_t item,
                                   uint8_t phase, uint8_t ring, uint8_t rough_pick)
{
  const mission_pose_t invalid = {0.0f, 0.0f, 0.0f, 0U};

  (void)batch; /* 批次/件号暂不影响坐标；参数保留以免改动状态机调用 */
  (void)item;

  switch (ctx)
  {
  case WPCTX_GOTO_QR: /* ST_GOTO_QR → 二维码板前 WP_QR */
    return MISSION_WP[WP_QR];

  case WPCTX_GOTO_RAW: /* pick=0 原料；pick=1 粗加工中心（放下后再拿起） */
    return MISSION_WP[(rough_pick != 0U) ? WP_PLACE_ROUGH : WP_RAW];

  case WPCTX_GOTO_PLACE: /* 粗加工/暂存中心 + 环号 Y 偏 */
    return place_with_ring((phase == 0U) ? WP_PLACE_ROUGH : WP_PLACE_TEMP, ring);

  case WPCTX_GOTO_HOME: /* ST_GOTO_HOME → 启停区 WP_HOME */
    return MISSION_WP[WP_HOME];

  default:
    return invalid;
  }
}
