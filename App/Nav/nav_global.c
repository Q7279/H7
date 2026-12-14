/**
 * @file nav_global.c
 * @brief 可见性图全局规划 + 路径投影前视 + 段内梯形 v_ref
 *
 * Plan 流水线：
 *   1) 4 块禁区 inflate → rects[]；非空 TempObs → AABB 并入同一 rects[]
 *   2) 起/终点若在任一矩形严格内部 → 失败
 *   3) 节点 = S + 各矩形角点 + G；边 = visible（无一矩形挡住）
 *   4) Dijkstra 最短路 → 回溯折线 → 共线压缩 → 填 s_cum
 *
 * Vref：每段梯形，段首 NAV_SEG_V0、段末 0；折点半开归下一段起步。
 * 可见性：seg_rect_hit_open（开集 Liang–Barsky；贴边/碰角不算挡）。
 * 临时障：s_temp[]，全 0 槽跳过；与禁区共用挡检，不另写一套。
 */
#include "nav_global.h"

#include <math.h>
#include <stdint.h>
#include <string.h>

/** 距离/分数哨兵 (m)，float 够用 */
#define NAV_INF 1.0e9f

/** 轴对齐矩形（已含膨胀）：[x0,x1]×[y0,y1]，单位 m */
typedef struct {
  float x0, y0, x1, y1;
} vg_rect_t;

/** 临时圆障槽：世界系圆心 + 自身半径 (m)；x=y=r=0 为空 */
typedef struct {
  float x, y, r;
} vg_temp_obs_t;

/*
 * 未膨胀禁区（场地中央四块 450 mm 方障），格式 {x0,y0,x1,y1}，单位 m。
 * 规划前由 inflate_raw 四周扩 NAV_ROBOT_R_M。
 */
static const float s_raw_rects[4][4] = {
    {0.55f, 0.55f, 1.00f, 1.00f}, /* 左下 */
    {1.40f, 0.55f, 1.85f, 1.00f}, /* 右下 */
    {0.55f, 1.40f, 1.00f, 1.85f}, /* 左上 */
    {1.40f, 1.40f, 1.85f, 1.85f}, /* 右上 */
};

/** 全局临时障表；由 TempObsSet 填写，Plan 时并入 rects */
static vg_temp_obs_t s_temp[NAV_TEMP_OBS_MAX];

/* ---- 小工具 ---- */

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

/** ‖a−b‖²，比欧氏距离少一次 sqrt，用于去重/比较 */
static float dist2(nav_vec2_t a, nav_vec2_t b)
{
  float dx = a.x - b.x;
  float dy = a.y - b.y;

  return dx * dx + dy * dy;
}

/** 1=该临时障槽未使用（全 0） */
static int temp_slot_empty(const vg_temp_obs_t *t)
{
  return (t->x == 0.0f && t->y == 0.0f && t->r == 0.0f) ? 1 : 0;
}

/**
 * 线段–矩形开集相交：1=进入矩形严格内部；贴边/碰角/单点相切 → 0。
 * 开集 Liang–Barsky（float）；禁区与临时 AABB 共用。
 */
static int seg_rect_hit_open(nav_vec2_t a, nav_vec2_t b, float xmin, float ymin,
                             float xmax, float ymax)
{
  float dx, dy, t0, t1;
  float p[4], q[4];
  float xm, ym;
  const float eps = 1.0e-9f;
  int i;

  /* 端点已在开矩形内 → 必撞 */
  if (a.x > xmin && a.x < xmax && a.y > ymin && a.y < ymax)
  {
    return 1;
  }
  if (b.x > xmin && b.x < xmax && b.y > ymin && b.y < ymax)
  {
    return 1;
  }

  /* 包围盒不相交 → 不撞 */
  if (fmaxf(a.x, b.x) < xmin || fminf(a.x, b.x) > xmax ||
      fmaxf(a.y, b.y) < ymin || fminf(a.y, b.y) > ymax)
  {
    return 0;
  }

  dx = b.x - a.x;
  dy = b.y - a.y;
  t0 = 0.0f;
  t1 = 1.0f;
  p[0] = -dx;
  p[1] = dx;
  p[2] = -dy;
  p[3] = dy;
  q[0] = a.x - xmin;
  q[1] = xmax - a.x;
  q[2] = a.y - ymin;
  q[3] = ymax - a.y;

  for (i = 0; i < 4; i++)
  {
    if (fabsf(p[i]) < 1.0e-12f)
    {
      if (q[i] < 0.0f)
      {
        return 0;
      }
    }
    else
    {
      float r = q[i] / p[i];

      if (p[i] < 0.0f)
      {
        if (r > t1)
        {
          return 0;
        }
        if (r > t0)
        {
          t0 = r;
        }
      }
      else
      {
        if (r < t0)
        {
          return 0;
        }
        if (r < t1)
        {
          t1 = r;
        }
      }
    }
  }

  if (t0 > t1)
  {
    return 0;
  }
  /* 参数区间退化成点（擦边）→ 开集不算挡 */
  if (t0 >= t1 - 1.0e-12f)
  {
    return 0;
  }

  /* 中点若贴在边界上 → 不算进入开集内部 */
  xm = a.x + 0.5f * (t0 + t1) * dx;
  ym = a.y + 0.5f * (t0 + t1) * dy;
  if (fabsf(xm - xmin) < eps || fabsf(xm - xmax) < eps)
  {
    return 0;
  }
  if (fabsf(ym - ymin) < eps || fabsf(ym - ymax) < eps)
  {
    return 0;
  }
  return 1;
}

/** 1=点在矩形开集内（边界上不算占用） */
static int point_in_rect_strict(float x, float y, const vg_rect_t *r)
{
  return (x > r->x0 && x < r->x1 && y > r->y0 && y < r->y1) ? 1 : 0;
}

/**
 * 1=a↔b 可见：对 rects[0..nrect) 无一被 seg_rect_hit_open 挡住。
 * rects 同时含膨胀禁区与临时障 AABB。
 */
static int visible(nav_vec2_t a, nav_vec2_t b, const vg_rect_t *rects, int nrect)
{
  int i;

  for (i = 0; i < nrect; i++)
  {
    if (seg_rect_hit_open(a, b, rects[i].x0, rects[i].y0, rects[i].x1,
                          rects[i].y1) != 0)
    {
      return 0;
    }
  }
  return 1;
}

/** 原始禁区 {x0,y0,x1,y1} 四周扩 NAV_ROBOT_R_M → 膨胀矩形 */
static void inflate_raw(const float raw[4], vg_rect_t *out)
{
  float d = NAV_ROBOT_R_M;

  out->x0 = raw[0] - d;
  out->y0 = raw[1] - d;
  out->x1 = raw[2] + d;
  out->y1 = raw[3] + d;
}

/**
 * 圆障 → 轴对齐外包盒，再加车体半径：半边长 = r_obs + NAV_ROBOT_R_M。
 * 用 AABB 近似圆，角点进可见性图（偏保守）。
 */
static void circle_to_aabb(float ox, float oy, float r_obs, vg_rect_t *out)
{
  float R = r_obs + NAV_ROBOT_R_M;

  out->x0 = ox - R;
  out->y0 = oy - R;
  out->x1 = ox + R;
  out->y1 = oy + R;
}

/** 把矩形四角压入节点表；过近重复点跳过，防节点爆 */
static void push_rect_corners(const vg_rect_t *r, nav_vec2_t *nodes, int *n)
{
  nav_vec2_t c[4];
  int i, j;

  c[0].x = r->x0;
  c[0].y = r->y0;
  c[1].x = r->x1;
  c[1].y = r->y0;
  c[2].x = r->x1;
  c[2].y = r->y1;
  c[3].x = r->x0;
  c[3].y = r->y1;
  for (i = 0; i < 4; i++)
  {
    int dup = 0;

    if (*n >= NAV_VG_NODE_MAX)
    {
      return;
    }
    for (j = 0; j < *n; j++)
    {
      if (dist2(nodes[j], c[i]) < 1.0e-8f)
      {
        dup = 1;
        break;
      }
    }
    if (dup == 0)
    {
      nodes[*n] = c[i];
      (*n)++;
    }
  }
}

/** 1=点落入任一矩形开集（起/终点合法性） */
static int point_in_any(float x, float y, const vg_rect_t *rects, int nrect)
{
  int i;

  for (i = 0; i < nrect; i++)
  {
    if (point_in_rect_strict(x, y, &rects[i]) != 0)
    {
      return 1;
    }
  }
  return 0;
}

/** 4 块固定禁区 + 非空临时圆障 AABB → rects[]；返回矩形数 */
static int collect_rects(vg_rect_t *rects)
{
  int nrect = 0;
  int i;

  for (i = 0; i < 4; i++)
  {
    inflate_raw(s_raw_rects[i], &rects[nrect]);
    nrect++;
  }
  for (i = 0; i < NAV_TEMP_OBS_MAX; i++)
  {
    if (temp_slot_empty(&s_temp[i]) == 0)
    {
      circle_to_aabb(s_temp[i].x, s_temp[i].y, s_temp[i].r, &rects[nrect]);
      nrect++;
    }
  }
  return nrect;
}

/** 回溯链 → 折线（共线压缩）→ 回填 s_cum/length；失败返回 -1 */
static int fill_path(nav_path_t *path, const nav_vec2_t *nodes, const int *chain,
                     int nchain, nav_vec2_t start, nav_vec2_t goal)
{
  int out_n = 0;
  int i;

  /* 正序写入 path，共线三点压成两端 */
  for (i = nchain - 1; i >= 0; i--)
  {
    nav_vec2_t p = nodes[chain[i]];

    if (out_n >= 2)
    {
      nav_vec2_t a = path->pts[out_n - 2];
      nav_vec2_t b = path->pts[out_n - 1];
      float cross = (b.x - a.x) * (p.y - a.y) - (b.y - a.y) * (p.x - a.x);

      if (fabsf(cross) < 1.0e-5f)
      {
        path->pts[out_n - 1] = p;
        continue;
      }
    }
    if (out_n >= NAV_PATH_MAX)
    {
      return -1;
    }
    path->pts[out_n] = p;
    out_n++;
  }
  path->n = out_n;

  if (path->n < 2)
  {
    return -1;
  }
  path->pts[0] = start;
  path->pts[path->n - 1] = goal;

  /* 弧长表：供 Project / Vref */
  path->s_cum[0] = 0.0f;
  path->length = 0.0f;
  for (i = 1; i < path->n; i++)
  {
    float dx = path->pts[i].x - path->pts[i - 1].x;
    float dy = path->pts[i].y - path->pts[i - 1].y;

    path->length += sqrtf(dx * dx + dy * dy);
    path->s_cum[i] = path->length;
  }
  return 0;
}

/* ---- 临时障 API ---- */

void NavGlobal_TempObsClear(void)
{
  memset(s_temp, 0, sizeof(s_temp));
}

void NavGlobal_TempObsSet(int idx, float x, float y, float r)
{
  if (idx < 0 || idx >= NAV_TEMP_OBS_MAX)
  {
    return;
  }
  if (r <= 0.0f)
  {
    s_temp[idx].x = 0.0f;
    s_temp[idx].y = 0.0f;
    s_temp[idx].r = 0.0f;
    return;
  }
  s_temp[idx].x = x;
  s_temp[idx].y = y;
  s_temp[idx].r = r;
}

void NavGlobal_Init(void)
{
  NavGlobal_TempObsClear();
}

/* ---- 可见性图规划 ---- */

int NavGlobal_Plan(nav_vec2_t start, nav_vec2_t goal, nav_path_t *path)
{
  vg_rect_t rects[4 + NAV_TEMP_OBS_MAX];
  nav_vec2_t nodes[NAV_VG_NODE_MAX];
  float gscore[NAV_VG_NODE_MAX];
  int8_t parent[NAV_VG_NODE_MAX];
  uint8_t used[NAV_VG_NODE_MAX];
  int chain[NAV_VG_NODE_MAX];
  int nrect, nnode, goal_i, nchain;
  int i, j, u, found;

  if (path == 0)
  {
    return -1;
  }
  memset(path, 0, sizeof(*path));

  /* ---- 1. 障碍矩形：固定禁区 + 非空临时障 AABB ---- */
  nrect = collect_rects(rects);

  /* ---- 2. 起/终点不得落在任一膨胀矩形内部 ---- */
  if (point_in_any(start.x, start.y, rects, nrect) != 0 ||
      point_in_any(goal.x, goal.y, rects, nrect) != 0)
  {
    return -1;
  }

  /* ---- 3. 节点：S → 各障角点 → G ---- */
  nnode = 0;
  nodes[nnode] = start;
  nnode++;
  for (i = 0; i < nrect; i++)
  {
    push_rect_corners(&rects[i], nodes, &nnode);
  }
  if (nnode >= NAV_VG_NODE_MAX)
  {
    return -1;
  }
  goal_i = nnode;
  nodes[nnode] = goal;
  nnode++;

  /* ---- 4. Dijkstra：仅 visible 的边可松弛，权为欧氏距离 ---- */
  for (i = 0; i < nnode; i++)
  {
    gscore[i] = NAV_INF;
    parent[i] = -1;
    used[i] = 0U;
  }
  gscore[0] = 0.0f;

  found = 0;
  for (;;)
  {
    float best = NAV_INF;

    u = -1;
    for (i = 0; i < nnode; i++)
    {
      if (used[i] == 0U && gscore[i] < best)
      {
        best = gscore[i];
        u = i;
      }
    }
    if (u < 0)
    {
      break;
    }
    used[u] = 1U;
    if (u == goal_i)
    {
      found = 1;
      break;
    }
    for (j = 0; j < nnode; j++)
    {
      float w, ng;

      if (used[j] != 0U || j == u)
      {
        continue;
      }
      if (visible(nodes[u], nodes[j], rects, nrect) == 0)
      {
        continue;
      }
      w = sqrtf(dist2(nodes[u], nodes[j]));
      ng = gscore[u] + w;
      if (ng < gscore[j])
      {
        gscore[j] = ng;
        parent[j] = (int8_t)u;
      }
    }
  }

  if (found == 0)
  {
    return -1;
  }

  /* ---- 5. 从 G 沿 parent 回溯到 S（chain 倒序） ---- */
  nchain = 0;
  u = goal_i;
  while (u >= 0)
  {
    if (nchain >= NAV_VG_NODE_MAX)
    {
      return -1;
    }
    chain[nchain] = u;
    nchain++;
    if (u == 0)
    {
      break;
    }
    u = parent[u];
  }
  if (nchain < 1 || chain[nchain - 1] != 0)
  {
    return -1;
  }

  /* ---- 6. 回溯链 → 折线（共线压缩）+ 弧长表 ---- */
  return fill_path(path, nodes, chain, nchain, start, goal);
}

/* ---- 段内梯形速度（段首 v0，段末 0） ---- */

/**
 * 段长 seg_len、距段首 sigma 处的参考速率。
 * 起步 NAV_SEG_V0_MPS →（可达则）NAV_VMAX → 段末减速到 0。
 */
static float trap_v(float sigma, float seg_len)
{
  float a = NAV_AMAX_MPS2;
  float vmax = NAV_VMAX_MPS;
  float v0 = NAV_SEG_V0_MPS;
  float sacc, sdec, vp2, vp;

  if (seg_len < 1e-4f)
  {
    return 0.0f;
  }
  if (v0 > vmax)
  {
    v0 = vmax;
  }
  if (sigma < 0.0f)
  {
    sigma = 0.0f;
  }
  if (sigma > seg_len)
  {
    sigma = seg_len;
  }

  /* vmax→0 与 v0→vmax 所需最短距离 */
  sdec = (vmax * vmax) / (2.0f * a);
  sacc = (vmax * vmax - v0 * v0) / (2.0f * a);
  if (sacc < 0.0f)
  {
    sacc = 0.0f;
  }

  if (sacc + sdec <= seg_len)
  {
    /* 长段：加速 → 匀速 → 减速到 0 */
    if (sigma <= sacc)
    {
      return sqrtf(v0 * v0 + 2.0f * a * sigma);
    }
    if (sigma >= seg_len - sdec)
    {
      return sqrtf(2.0f * a * (seg_len - sigma));
    }
    return vmax;
  }

  /* 短段：达不到 vmax。峰值满足 (vp²−v0²)/(2a) + vp²/(2a) = seg_len */
  vp2 = a * seg_len + 0.5f * v0 * v0;
  if (vp2 <= v0 * v0 + 1e-8f)
  {
    /* 只能 v0→0：按弧长比例收到 0 */
    return v0 * (1.0f - sigma / seg_len);
  }
  vp = sqrtf(vp2);
  if (vp > vmax)
  {
    vp = vmax;
  }
  sacc = (vp * vp - v0 * v0) / (2.0f * a);
  if (sigma <= sacc)
  {
    return sqrtf(v0 * v0 + 2.0f * a * sigma);
  }
  return sqrtf(fmaxf(0.0f, 2.0f * a * (seg_len - sigma)));
}

/**
 * s 所在段：非末段按 [s0,s1) 半开、末段闭区间；返回段号，*sigma 为段内偏移。
 * 调用方保证 path->n ≥ 2 且 s 已 clamp 到 [0, length]。
 */
static int nav_seg_at(const nav_path_t *path, float s, float *sigma)
{
  int i;

  for (i = 1; i < path->n; i++)
  {
    if (s < path->s_cum[i] - 1e-6f ||
        (i == path->n - 1 && s <= path->s_cum[i] + 1e-6f))
    {
      *sigma = s - path->s_cum[i - 1];
      return i - 1;
    }
  }
  /* 浮点边界兜底：归末段 */
  *sigma = path->length - path->s_cum[path->n - 2];
  return path->n - 2;
}

float NavGlobal_Vref(const nav_path_t *path, float s)
{
  float sigma;
  int seg, i;

  if (path == 0 || path->n < 2)
  {
    return 0.0f;
  }
  s = clampf(s, 0.0f, path->length);

  /* 距非终点折点很近：归下一段起点，避免停在上一段末速 0 */
  for (i = 1; i < path->n - 1; i++)
  {
    if (s < path->s_cum[i] && (path->s_cum[i] - s) <= NAV_SEG_SWITCH_M)
    {
      s = path->s_cum[i];
      break;
    }
  }

  seg = nav_seg_at(path, s, &sigma);
  return trap_v(sigma, path->s_cum[seg + 1] - path->s_cum[seg]);
}

/* ---- 投影 + 前视 ---- */

void NavGlobal_Project(const nav_path_t *path, nav_vec2_t pose, float *s_out,
                       nav_vec2_t *carrot)
{
  int i;
  float best_d2 = NAV_INF;
  float s_closest = 0.0f;
  float s_carrot;

  if (path == 0 || path->n < 2)
  {
    if (s_out)
    {
      *s_out = 0.0f;
    }
    if (carrot)
    {
      *carrot = pose;
    }
    return;
  }

  /* 各段上最近点：参数 t∈[0,1]，取 d² 最小者 → 弧长 s_closest */
  for (i = 0; i < path->n - 1; i++)
  {
    float ax = path->pts[i].x;
    float ay = path->pts[i].y;
    float bx = path->pts[i + 1].x;
    float by = path->pts[i + 1].y;
    float abx = bx - ax;
    float aby = by - ay;
    float ab2 = abx * abx + aby * aby;
    float t = 0.0f;
    float px, py, dx, dy, d2;

    if (ab2 > 1e-8f)
    {
      t = ((pose.x - ax) * abx + (pose.y - ay) * aby) / ab2;
      t = clampf(t, 0.0f, 1.0f);
    }
    px = ax + t * abx;
    py = ay + t * aby;
    dx = pose.x - px;
    dy = pose.y - py;
    d2 = dx * dx + dy * dy;
    if (d2 < best_d2)
    {
      best_d2 = d2;
      s_closest = path->s_cum[i] + t * (path->s_cum[i + 1] - path->s_cum[i]);
    }
  }

  if (s_out)
  {
    *s_out = s_closest;
  }

  /* 沿路径再往前 NAV_LOOKAHEAD_M → carrot */
  s_carrot = s_closest + NAV_LOOKAHEAD_M;
  if (s_carrot > path->length)
  {
    s_carrot = path->length;
  }

  if (carrot)
  {
    for (i = 1; i < path->n; i++)
    {
      if (s_carrot <= path->s_cum[i] + 1e-6f)
      {
        float s0 = path->s_cum[i - 1];
        float seg = path->s_cum[i] - s0;
        float u = (seg > 1e-6f) ? ((s_carrot - s0) / seg) : 1.0f;

        carrot->x = path->pts[i - 1].x + u * (path->pts[i].x - path->pts[i - 1].x);
        carrot->y = path->pts[i - 1].y + u * (path->pts[i].y - path->pts[i - 1].y);
        return;
      }
    }
    *carrot = path->pts[path->n - 1];
  }
}
