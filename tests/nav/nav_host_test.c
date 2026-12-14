/**
 * @file nav_host_test.c
 * @brief 路径规划主机测试：随机起点 → 二维码 WP_QR，检查不穿禁区。
 *
 * 只取纯软件部分（nav_global.c + mission_waypoints.c），不依赖 HAL。
 * 构建（有主机编译器时）：
 *   cc -O2 -I App/Nav -I App/Mission tests/nav/nav_host_test.c \
 *      App/Nav/nav_global.c App/Mission/mission_waypoints.c -lm -o nav_host_test
 *   ./nav_host_test [N]
 *
 * 判定：
 *   起点在膨胀禁区内 → 规划应返回 -1；
 *   起点自由 → 规划应成功，且折线每 1 cm 采样都不在禁区内部；
 *   终点必须是 WP_QR，起点必须原样保留。
 */
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "mission_waypoints.h"
#include "nav_cfg.h"
#include "nav_global.h"
#include "nav_types.h"

/* 独立副本（与 nav_global.c 的 s_raw_rects 相同数值），只用于校验 */
static const float k_raw[4][4] = {
    {0.55f, 0.55f, 1.00f, 1.00f},
    {1.40f, 0.55f, 1.85f, 1.00f},
    {0.55f, 1.40f, 1.00f, 1.85f},
    {1.40f, 1.40f, 1.85f, 1.85f},
};

static int blocked(float x, float y)
{
  const float d = NAV_ROBOT_R_M;
  int i;

  for (i = 0; i < 4; i++)
  {
    if (x > k_raw[i][0] - d && x < k_raw[i][2] + d &&
        y > k_raw[i][1] - d && y < k_raw[i][3] + d)
    {
      return 1;
    }
  }
  return 0;
}

/** 折线每 1 cm 采样，任一落在禁区内部返回 0 */
static int path_clear(const nav_path_t *p)
{
  int i, k;

  for (i = 1; i < p->n; i++)
  {
    float dx = p->pts[i].x - p->pts[i - 1].x;
    float dy = p->pts[i].y - p->pts[i - 1].y;
    float len = sqrtf(dx * dx + dy * dy);
    int steps = (int)(len / 0.01f) + 1;

    for (k = 0; k <= steps; k++)
    {
      float u = (float)k / (float)steps;

      if (blocked(p->pts[i - 1].x + u * dx, p->pts[i - 1].y + u * dy))
      {
        return 0;
      }
    }
  }
  return 1;
}

/* 实际碰撞判定：raw 禁区 + 车体半径（固定 0.15，不随规划余量变） */
#define PHYS_R 0.15f

static int physical_hit(float x, float y, float *depth)
{
  int i;

  for (i = 0; i < 4; i++)
  {
    float x0 = k_raw[i][0] - PHYS_R;
    float x1 = k_raw[i][2] + PHYS_R;
    float y0 = k_raw[i][1] - PHYS_R;
    float y1 = k_raw[i][3] + PHYS_R;

    if (x > x0 && x < x1 && y > y0 && y < y1)
    {
      float d = fminf(fminf(x - x0, x1 - x),
                      fminf(y - y0, y1 - y));

      if (d > *depth)
      {
        *depth = d;
      }
      return 1;
    }
  }
  return 0;
}

/** 最坏 3 cm 偏差：沿路径每点法向 ±dev，返回命中样本数（*worst 为最大穿入 m） */
static int deviation_hits(const nav_path_t *p, float dev, float *worst)
{
  int i, k;
  int hits = 0;

  for (i = 1; i < p->n; i++)
  {
    float dx = p->pts[i].x - p->pts[i - 1].x;
    float dy = p->pts[i].y - p->pts[i - 1].y;
    float len = sqrtf(dx * dx + dy * dy);
    float nx, ny;
    int steps;

    if (len < 1e-9f)
    {
      continue;
    }
    nx = -dy / len;
    ny = dx / len;
    steps = (int)(len / 0.01f) + 1;

    for (k = 0; k <= steps; k++)
    {
      float u = (float)k / (float)steps;
      float px = p->pts[i - 1].x + u * dx;
      float py = p->pts[i - 1].y + u * dy;
      int sgn;

      for (sgn = -1; sgn <= 1; sgn += 2)
      {
        float d = 0.0f;

        if (physical_hit(px + (float)sgn * dev * nx,
                         py + (float)sgn * dev * ny, &d))
        {
          hits++;
          if (d > *worst)
          {
            *worst = d;
          }
        }
      }
    }
  }
  return hits;
}

static uint32_t s_rng = 0x12345678U;

static float frnd(void)
{
  s_rng = s_rng * 1664525U + 1013904223U;
  return (float)(s_rng >> 8) / 16777216.0f;
}

int main(int argc, char **argv)
{
  int n = (argc > 1) ? atoi(argv[1]) : 2000;
  int dev_mm = (argc > 2) ? atoi(argv[2]) : 30;
  float dev = (float)dev_mm * 0.001f;
  int i;
  int free_n = 0, free_ok = 0, free_fail = 0;
  int blk_n = 0, blk_ok = 0, blk_unexpected = 0;
  int path_bad = 0;
  int dev_paths = 0, dev_samples = 0;
  float dev_worst = 0.0f;
  float gx = MISSION_WP[WP_QR].x;
  float gy = MISSION_WP[WP_QR].y;
  float worst = 1e9f;

  for (i = 0; i < n; i++)
  {
    nav_path_t path;
    nav_vec2_t start, goal;
    int plan;

    start.x = frnd() * 2.4f;
    start.y = frnd() * 2.4f;
    goal.x = gx;
    goal.y = gy;

    plan = (NavGlobal_Plan(start, goal, &path) == 0) ? 1 : 0;

    if (blocked(start.x, start.y))
    {
      blk_n++;
      if (plan == 0)
      {
        blk_ok++;
      }
      else
      {
        blk_unexpected++;
      }
      continue;
    }

    free_n++;
    if (plan == 0)
    {
      free_fail++;
      continue;
    }
    if (path.n < 2 || !path_clear(&path) ||
        path.pts[0].x != start.x || path.pts[0].y != start.y ||
        path.pts[path.n - 1].x != gx || path.pts[path.n - 1].y != gy)
    {
      path_bad++;
      continue;
    }
    free_ok++;

    if (dev > 0.0f)
    {
      float d = 0.0f;
      int h = deviation_hits(&path, dev, &d);

      if (h > 0)
      {
        dev_paths++;
        dev_samples += h;
      }
      if (d > dev_worst)
      {
        dev_worst = d;
      }
    }

    {
      int k, j;
      for (k = 1; k < path.n; k++)
      {
        float dx = path.pts[k].x - path.pts[k - 1].x;
        float dy = path.pts[k].y - path.pts[k - 1].y;
        float len = sqrtf(dx * dx + dy * dy);
        int steps = (int)(len / 0.01f) + 1;

        for (j = 0; j <= steps; j++)
        {
          float u = (float)j / (float)steps;
          float x = path.pts[k - 1].x + u * dx;
          float y = path.pts[k - 1].y + u * dy;
          int r;

          for (r = 0; r < 4; r++)
          {
            float ddx = 0.0f, ddy = 0.0f, dist;
            float x0 = k_raw[r][0] - NAV_ROBOT_R_M;
            float x1 = k_raw[r][2] + NAV_ROBOT_R_M;
            float y0 = k_raw[r][1] - NAV_ROBOT_R_M;
            float y1 = k_raw[r][3] + NAV_ROBOT_R_M;

            if (x < x0) ddx = x0 - x;
            else if (x > x1) ddx = x - x1;
            if (y < y0) ddy = y0 - y;
            else if (y > y1) ddy = y - y1;
            dist = sqrtf(ddx * ddx + ddy * ddy);
            if (dist < worst) worst = dist;
          }
        }
      }
    }
  }

  printf("cases=%d free=%d blocked=%d\n", n, free_n, blk_n);
  printf("free: plan_ok=%d plan_fail=%d path_bad=%d\n", free_ok, free_fail, path_bad);
  printf("blocked_start: expect_fail_ok=%d unexpected_plan=%d\n", blk_ok, blk_unexpected);
  printf("min_clearance=%.4f m\n", (double)worst);
  if (dev > 0.0f)
  {
    printf("dev=%dmm: paths_hit=%d samples_hit=%d max_penetration=%.1f mm\n",
           dev_mm, dev_paths, dev_samples, (double)(dev_worst * 1000.0f));
  }

  if (free_fail == 0 && path_bad == 0 && blk_unexpected == 0 && free_n > 0)
  {
    printf("RESULT PASS\n");
    return 0;
  }
  printf("RESULT FAIL\n");
  return 1;
}
