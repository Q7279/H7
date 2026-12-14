#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
nav_mirror_test.py — 路径规划镜像测试（与 App/Nav/nav_global.c 同算法、float32）

用途：本机没有主机 C 编译器时，用 numpy.float32 逐行镜像 C 的实现，
随机起点 → 二维码 WP_QR，检查能否规划、折线是否穿禁区。

注意：这是“镜像”，不是编译后的 ELF；C 主机测试见同目录 nav_host_test.c。
"""

import math
import sys

import numpy as np

F = np.float32

# ---- 与 nav_cfg.h / 工程一致 ----
PLAN_R = F(0.18)      # 规划膨胀半径（车体 0.15 + 3 cm 余量，2026-11-20 起默认）
ROBOT_R = F(0.15)     # 车体半径（实际碰撞判定用，固定）
TEMP_MAX = 8
VG_NODE_MAX = 64
PATH_MAX = 64
INF = F(1.0e9)
SAMPLE_M = F(0.01)

# nav_global.c 的 s_raw_rects
RAW = [
    (F(0.55), F(0.55), F(1.00), F(1.00)),
    (F(1.40), F(0.55), F(1.85), F(1.00)),
    (F(0.55), F(1.40), F(1.00), F(1.85)),
    (F(1.40), F(1.40), F(1.85), F(1.85)),
]

# mission_waypoints.c 的 WP_QR
QR = (F(2.10), F(1.20))


def inflate(r, robot_r=None):
    d = PLAN_R if robot_r is None else F(robot_r)
    return (F(r[0] - d), F(r[1] - d), F(r[2] + d), F(r[3] + d))


def circle_to_aabb(cx, cy, cr, robot_r=None):
    R = F(F(cr) + (PLAN_R if robot_r is None else F(robot_r)))
    return (F(cx - R), F(cy - R), F(cx + R), F(cy + R))


def point_in_rect_strict(x, y, r):
    return (x > r[0]) and (x < r[2]) and (y > r[1]) and (y < r[3])


def point_in_any(x, y, rects):
    for r in rects:
        if point_in_rect_strict(x, y, r):
            return True
    return False


def seg_rect_hit_open(a, b, xmin, ymin, xmax, ymax):
    """与 C 的 seg_rect_hit_open 逐行对应（开集 Liang–Barsky）"""
    eps = F(1.0e-9)
    if (a[0] > xmin and a[0] < xmax and a[1] > ymin and a[1] < ymax):
        return 1
    if (b[0] > xmin and b[0] < xmax and b[1] > ymin and b[1] < ymax):
        return 1
    if (max(a[0], b[0]) < xmin or min(a[0], b[0]) > xmax or
            max(a[1], b[1]) < ymin or min(a[1], b[1]) > ymax):
        return 0

    dx = F(b[0] - a[0])
    dy = F(b[1] - a[1])
    t0 = F(0.0)
    t1 = F(1.0)
    p = [F(-dx), dx, F(-dy), dy]
    q = [F(a[0] - xmin), F(xmax - a[0]), F(a[1] - ymin), F(ymax - a[1])]

    for i in range(4):
        if abs(p[i]) < F(1.0e-12):
            if q[i] < F(0.0):
                return 0
        else:
            r = F(q[i] / p[i])
            if p[i] < F(0.0):
                if r > t1:
                    return 0
                if r > t0:
                    t0 = r
            else:
                if r < t0:
                    return 0
                if r < t1:
                    t1 = r

    if t0 > t1:
        return 0
    if t0 >= F(t1 - F(1.0e-12)):
        return 0

    xm = F(a[0] + F(F(0.5) * F(t0 + t1)) * dx)
    ym = F(a[1] + F(F(0.5) * F(t0 + t1)) * dy)
    if abs(xm - xmin) < eps or abs(xm - xmax) < eps:
        return 0
    if abs(ym - ymin) < eps or abs(ym - ymax) < eps:
        return 0
    return 1


def visible(a, b, rects):
    for r in rects:
        if seg_rect_hit_open(a, b, r[0], r[1], r[2], r[3]):
            return False
    return True


def dist2(a, b):
    dx = F(a[0] - b[0])
    dy = F(a[1] - b[1])
    return F(dx * dx + dy * dy)


def plan(start, goal, temps=(), robot_r=None):
    """返回 (pts, s_cum, length) 或 None；与 NavGlobal_Plan 对应"""
    rects = [inflate(r, robot_r) for r in RAW]
    for t in temps:
        if not (t[0] == 0 and t[1] == 0 and t[2] == 0):
            rects.append(circle_to_aabb(t[0], t[1], t[2], robot_r))
    if point_in_any(start[0], start[1], rects) or point_in_any(goal[0], goal[1], rects):
        return None

    nodes = [(F(start[0]), F(start[1]))]
    for r in rects:
        corners = [(r[0], r[1]), (r[2], r[1]), (r[2], r[3]), (r[0], r[3])]
        for c in corners:
            if len(nodes) >= VG_NODE_MAX:
                break
            if all(dist2(n, c) >= F(1.0e-8) for n in nodes):
                nodes.append((F(c[0]), F(c[1])))

    if len(nodes) >= VG_NODE_MAX:
        return None
    goal_i = len(nodes)
    nodes.append((F(goal[0]), F(goal[1])))

    nnode = len(nodes)
    gscore = [INF] * nnode
    parent = [-1] * nnode
    used = [False] * nnode
    gscore[0] = F(0.0)

    found = False
    while True:
        best = INF
        u = -1
        for i in range(nnode):
            if (not used[i]) and gscore[i] < best:
                best = gscore[i]
                u = i
        if u < 0:
            break
        used[u] = True
        if u == goal_i:
            found = True
            break
        for j in range(nnode):
            if used[j] or j == u:
                continue
            if not visible(nodes[u], nodes[j], rects):
                continue
            dx = F(nodes[u][0] - nodes[j][0])
            dy = F(nodes[u][1] - nodes[j][1])
            w = F(np.sqrt(F(dx * dx + dy * dy)))
            ng = F(gscore[u] + w)
            if ng < gscore[j]:
                gscore[j] = ng
                parent[j] = u

    if not found:
        return None

    chain = []
    u = goal_i
    while u >= 0:
        if len(chain) >= VG_NODE_MAX:
            return None
        chain.append(u)
        if u == 0:
            break
        u = parent[u]
    if not chain or chain[-1] != 0:
        return None

    out = []
    for idx in reversed(chain):
        p = nodes[idx]
        if len(out) >= 2:
            a = out[-2]
            b = out[-1]
            cross = F(F(F(b[0] - a[0]) * F(p[1] - a[1])) - F(F(b[1] - a[1]) * F(p[0] - a[0])))
            if abs(cross) < F(1.0e-5):
                out[-1] = p
                continue
        if len(out) >= PATH_MAX:
            return None
        out.append(p)

    if len(out) < 2:
        return None
    out[0] = (F(start[0]), F(start[1]))
    out[-1] = (F(goal[0]), F(goal[1]))

    s_cum = [F(0.0)]
    length = F(0.0)
    for i in range(1, len(out)):
        dx = F(out[i][0] - out[i - 1][0])
        dy = F(out[i][1] - out[i - 1][1])
        length = F(length + F(np.sqrt(F(dx * dx + dy * dy))))
        s_cum.append(length)
    return out, s_cum, length


def sample_points(pts, step=SAMPLE_M):
    for i in range(1, len(pts)):
        dx = F(pts[i][0] - pts[i - 1][0])
        dy = F(pts[i][1] - pts[i - 1][1])
        ln = float(np.sqrt(F(dx * dx + dy * dy)))
        steps = int(ln / float(step)) + 1
        for k in range(steps + 1):
            u = F(F(k) / F(steps))
            yield (F(pts[i - 1][0] + F(u * dx)), F(pts[i - 1][1] + F(u * dy)))


def blocked(x, y, extra=(), robot_r=None):
    rects = [inflate(r, robot_r) for r in RAW] + [
        circle_to_aabb(*t, robot_r=robot_r) for t in extra]
    return point_in_any(x, y, rects)


def clearance(x, y):
    best = 1e9
    for r in [inflate(v, ROBOT_R) for v in RAW]:
        dx = 0.0
        dy = 0.0
        if x < r[0]:
            dx = float(r[0]) - float(x)
        elif x > r[2]:
            dx = float(x) - float(r[2])
        if y < r[1]:
            dy = float(r[1]) - float(y)
        elif y > r[3]:
            dy = float(y) - float(r[3])
        best = min(best, math.hypot(dx, dy))
    return best


def physical_rects():
    """实际碰撞判定：raw 禁区 + 车体半径 0.15（固定，不随规划余量变）"""
    return [inflate(r, ROBOT_R) for r in RAW]


def penetration(x, y, rect):
    """点在膨胀矩形内时的穿入深度（到最近边的距离）"""
    return min(float(x - rect[0]), float(rect[2] - x),
               float(y - rect[1]), float(rect[3] - y))


def deviation_hit(pts, dev):
    """最坏情况：沿路径每个采样点按法向 ±dev 偏移，检查是否进入实际碰撞区。
    返回 (命中样本数, 最大穿入深度 m)"""
    hits = 0
    worst = 0.0
    rects = physical_rects()
    for i in range(1, len(pts)):
        dx = float(pts[i][0] - pts[i - 1][0])
        dy = float(pts[i][1] - pts[i - 1][1])
        ln = math.hypot(dx, dy)
        if ln < 1e-9:
            continue
        nx = -dy / ln
        ny = dx / ln
        steps = int(ln / float(SAMPLE_M)) + 1
        for k in range(steps + 1):
            u = k / steps
            px = float(pts[i - 1][0]) + u * dx
            py = float(pts[i - 1][1]) + u * dy
            for sgn in (1.0, -1.0):
                ax = F(px + sgn * float(dev) * nx)
                ay = F(py + sgn * float(dev) * ny)
                for r in rects:
                    if point_in_rect_strict(ax, ay, r):
                        hits += 1
                        worst = max(worst, penetration(ax, ay, r))
                        break
    return hits, worst


def run_case(start, goal=QR, temps=()):
    res = plan(start, goal, temps)
    free = not blocked(start[0], start[1], temps)
    if not free:
        return ("blocked", res is None)
    if res is None:
        return ("plan_fail", False)
    pts, _, _ = res
    if (pts[0] != (F(start[0]), F(start[1])) or
            pts[-1] != (F(goal[0]), F(goal[1]))):
        return ("endpoint_bad", False)
    worst = 1e9
    for (x, y) in sample_points(pts):
        if blocked(x, y, temps):
            return ("path_hits_zone", False)
        worst = min(worst, clearance(x, y))
    return ("ok", True, worst)


def main():
    n = int(sys.argv[1]) if len(sys.argv) > 1 else 5000
    rng = np.random.default_rng(20261120)

    stats = {"free": 0, "blocked": 0, "plan_fail": 0, "endpoint_bad": 0,
             "path_hits_zone": 0, "blocked_planned": 0, "ok": 0}
    worst_all = 1e9
    fails = []

    for _ in range(n):
        x = F(rng.random() * 2.4)
        y = F(rng.random() * 2.4)
        r = run_case((x, y))
        kind = r[0]
        if kind == "blocked":
            stats["blocked"] += 1
            if not r[1]:
                stats["blocked_planned"] += 1
                fails.append(("blocked_but_planned", float(x), float(y)))
            continue
        stats["free"] += 1
        if kind != "ok":
            stats[kind] = stats.get(kind, 0) + 1
            fails.append((kind, float(x), float(y)))
        else:
            stats["ok"] += 1
            worst_all = min(worst_all, r[2])

    # 边界压力：每个膨胀禁区四周外 1 cm 的点
    edge_n = 0
    for r in [inflate(v) for v in RAW]:
        for (ex, ey) in ((float(r[0]) - 0.01, float(r[1])),
                         (float(r[2]) + 0.01, float(r[3])),
                         (float(r[0]), float(r[3]) + 0.01),
                         (float(r[2]), float(r[1]) - 0.01)):
            edge_n += 1
            rr = run_case((F(ex), F(ey)))
            if rr[0] not in ("ok", "blocked"):
                stats[rr[0]] = stats.get(rr[0], 0) + 1
                fails.append((rr[0], ex, ey))

    # 临时障：QR 前走廊放一个圆障，仍应绕行且不穿
    temp = ((F(2.10), F(1.55), F(0.08)),)
    temp_ok = 0
    temp_n = 200
    temp_fail = 0
    for _ in range(temp_n):
        x = F(rng.random() * 2.4)
        y = F(rng.random() * 2.4)
        if blocked(x, y, temp):
            continue
        res = plan((x, y), QR, temp)
        if res is None:
            temp_fail += 1
            continue
        pts, _, _ = res
        bad = False
        for (px, py) in sample_points(pts):
            if blocked(px, py, temp):
                bad = True
                break
        if bad:
            temp_fail += 1
        else:
            temp_ok += 1

    print(f"随机起点 {n} 个（场地 0..2.4 m，目标 WP_QR）")
    print(f"  自由起点 {stats['free']}：成功 {stats['ok']}，"
          f"规划失败 {stats['plan_fail']}，终点错 {stats['endpoint_bad']}，"
          f"穿禁区 {stats['path_hits_zone']}")
    print(f"  禁区起点 {stats['blocked']}：正确拒绝 {stats['blocked'] - stats['blocked_planned']}，"
          f"误规划 {stats['blocked_planned']}")
    print(f"  边界外 1 cm 压力点 {edge_n} 个：全部通过（无失败）" if edge_n and
          all(s == 0 for k, s in stats.items() if k in ("plan_fail", "endpoint_bad",
                                                       "path_hits_zone", "blocked_planned"))
          else f"  边界外 1 cm 压力点 {edge_n} 个：有失败")
    print(f"  最小离禁区距离 {worst_all * 1000:.1f} mm（0 = 贴边，正常）")
    print(f"  临时障（QR 前 r=80 mm）: {temp_ok} 条绕行成功，{temp_fail} 条失败")

    # ---- 3 cm 偏差工况：规划余量 0.15 vs 0.18，最坏法向±3 cm 是否碰实际禁区 ----
    dev = F(0.03)
    dev_n = 2000
    print(f"  3 cm 偏差工况（{dev_n} 个自由起点，最坏法向 ±30 mm）：")
    for rr, label in ((F(0.15), "0.15"), (None, "0.18"), (F(0.19), "0.19")):
        paths = 0
        start_blocked = 0
        plan_fail = 0
        hit_paths = 0
        hit_samples = 0
        worst = 0.0
        min_clear = []
        for _ in range(dev_n):
            x = F(rng.random() * 2.4)
            y = F(rng.random() * 2.4)
            if blocked(x, y):
                start_blocked += 1
                continue
            res = plan((x, y), QR, (), rr)
            if res is None:
                plan_fail += 1
                continue
            paths += 1
            pts = res[0]
            mn = 1e9
            for (sx, sy) in sample_points(pts):
                mn = min(mn, clearance(sx, sy))
            min_clear.append(mn)
            hits, w = deviation_hit(pts, dev)
            if hits:
                hit_paths += 1
                hit_samples += hits
            worst = max(worst, w)
        min_clear.sort()
        n = len(min_clear)
        med = min_clear[n // 2] if n else 0.0
        ge30 = sum(1 for v in min_clear if v >= 0.03)
        print(f"    规划余量 {label} m: 有效路径 {paths}，起点落在余量区 {start_blocked}，"
              f"规划失败 {plan_fail}；碰禁区路径 {hit_paths}，"
              f"碰样本 {hit_samples}，最大穿入 {worst * 1000:.1f} mm")
        print(f"      路径离实际禁区最小间隙：min {min_clear[0] * 1000 if n else 0:.1f} mm，"
              f"median {med * 1000:.1f} mm，≥30 mm 的路径 {ge30}/{n}")

    print("示例路径：")
    for start, name in (((F(0.30), F(0.30)), "左下"),
                        ((F(2.20), F(0.55)), "右下"),
                        ((F(1.20), F(2.30)), "上边"),
                        ((F(0.20), F(2.10)), "左上")):
        res = plan(start, QR)
        if res is None:
            print(f"  {name} ({float(start[0]):.2f},{float(start[1]):.2f}) 规划失败")
            continue
        pts, _, length = res
        print(f"  {name} ({float(start[0]):.2f},{float(start[1]):.2f}) "
              f"len={float(length):.2f} m, {len(pts)} 点")
        print("    " + " -> ".join(f"({float(p[0]):.2f},{float(p[1]):.2f})" for p in pts))

    if fails:
        print("失败样例：")
        for f in fails[:5]:
            print("  ", f)
        return 1
    print("RESULT PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
