"""Path planning di grid dari objek yang terdeteksi. Murni numpy/OpenCV (tanpa ROS).

Ide: bola/kotak jadi rintangan, di-inflate sebesar jari-jari robot. Biaya sel naik kalau dekat
rintangan, jadi A* otomatis memilih jalur di TENGAH sela-sela bola (bukan mepet)."""
import heapq
import math

import cv2
import numpy as np

SQ2 = math.sqrt(2.0)
NB = [(1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
      (1, 1, SQ2), (1, -1, SQ2), (-1, 1, SQ2), (-1, -1, SQ2)]


class Grid:
    def __init__(self, xmin, xmax, ymin, ymax, res):
        self.xmin, self.ymin, self.res = xmin, ymin, res
        self.w = int(math.ceil((xmax - xmin) / res))
        self.h = int(math.ceil((ymax - ymin) / res))

    def to_cell(self, x, y):
        return int(math.floor((x - self.xmin) / self.res)), int(math.floor((y - self.ymin) / self.res))

    def to_world(self, ix, iy):
        return self.xmin + (ix + 0.5) * self.res, self.ymin + (iy + 0.5) * self.res

    def inside(self, ix, iy):
        return 0 <= ix < self.w and 0 <= iy < self.h


def build_raw(grid, circles, rects, wall_cells=2):
    """circles: [(x,y,r)], rects: [(xmin,ymin,xmax,ymax)]. Hasil: uint8 (1 = rintangan)."""
    raw = np.zeros((grid.h, grid.w), np.uint8)
    for x, y, r in circles:
        cx, cy = grid.to_cell(x, y)
        cv2.circle(raw, (cx, cy), max(1, int(round(r / grid.res))), 1, -1)
    for x1, y1, x2, y2 in rects:
        a = grid.to_cell(x1, y1)
        b = grid.to_cell(x2, y2)
        cv2.rectangle(raw, a, b, 1, -1)
    raw[:wall_cells, :] = 1
    raw[-wall_cells:, :] = 1
    raw[:, :wall_cells] = 1
    raw[:, -wall_cells:] = 1
    return raw


def clearance(grid, raw):
    free = (raw == 0).astype(np.uint8)
    return cv2.distanceTransform(free, cv2.DIST_L2, 5) * grid.res  # meter ke rintangan terdekat


def make_cost(dist, robot_r, safe_d, weight):
    cost = 1.0 + weight * np.clip((safe_d - dist) / safe_d, 0.0, 1.0) ** 2
    cost[dist < robot_r] = np.inf
    return cost


def _nearest_free(cost, c, maxr):
    h, w = cost.shape
    best, bd = None, 1e9
    for dy in range(-maxr, maxr + 1):
        for dx in range(-maxr, maxr + 1):
            x, y = c[0] + dx, c[1] + dy
            if 0 <= x < w and 0 <= y < h and np.isfinite(cost[y, x]):
                d = dx * dx + dy * dy
                if d < bd:
                    best, bd = (x, y), d
    return best


def astar(cost, start, goal):
    """cost: array (h,w), inf = terlarang. start/goal: (ix,iy). Return list sel atau None."""
    h, w = cost.shape
    flat = cost.ravel().tolist()
    s, g = start[1] * w + start[0], goal[1] * w + goal[0]
    gx, gy = goal

    def hfun(i):
        dx, dy = abs(i % w - gx), abs(i // w - gy)
        return (dx + dy) + (SQ2 - 2.0) * min(dx, dy)

    gs = {s: 0.0}
    came = {}
    pq = [(hfun(s), s)]
    closed = set()
    while pq:
        _, i = heapq.heappop(pq)
        if i == g:
            path = [i]
            while path[-1] in came:
                path.append(came[path[-1]])
            return [(p % w, p // w) for p in reversed(path)]
        if i in closed:
            continue
        closed.add(i)
        x, y = i % w, i // w
        for dx, dy, st in NB:
            nx, ny = x + dx, y + dy
            if not (0 <= nx < w and 0 <= ny < h):
                continue
            j = ny * w + nx
            cj = flat[j]
            if cj == math.inf or j in closed:
                continue
            if dx and dy and (flat[y * w + nx] == math.inf or flat[ny * w + x] == math.inf):
                continue  # jangan memotong sudut rintangan
            ng = gs[i] + st * 0.5 * (flat[i] + cj)
            if ng < gs.get(j, 1e18):
                gs[j] = ng
                came[j] = i
                heapq.heappush(pq, (ng + hfun(j), j))
    return None


def _line_is_free(a, b, grid, cost):
    """Periksa seluruh segmen, bukan hanya titik ujung, pada interval <= setengah sel."""
    a, b = np.asarray(a, float), np.asarray(b, float)
    length = float(np.linalg.norm(b - a))
    n = max(2, int(math.ceil(length / max(grid.res * 0.5, 1e-3))) + 1)
    for t in np.linspace(0.0, 1.0, n):
        x, y = a + t * (b - a)
        ix, iy = grid.to_cell(float(x), float(y))
        if not grid.inside(ix, iy) or not np.isfinite(cost[iy, ix]):
            return False
    return True


def shortcut(path_w, grid, cost):
    """Pangkas titik grid yang tidak perlu, hanya bila garis penggantinya bebas rintangan."""
    if len(path_w) < 3:
        return [tuple(p) for p in path_w]
    pts = [np.asarray(p, float) for p in path_w]
    out, i = [pts[0]], 0
    while i < len(pts) - 1:
        j = len(pts) - 1
        while j > i + 1 and not _line_is_free(pts[i], pts[j], grid, cost):
            j -= 1
        out.append(pts[j])
        i = j
    return [tuple(p) for p in out]


def smooth(path_w, grid, cost, passes=2, win=5):
    """Sederhanakan jalur hanya jika garis lurus yang menggantikan titik-titik aman.

    Tidak memakai moving-average yang dapat menggeser titik melewati sudut rintangan.
    """
    return shortcut(path_w, grid, cost)


def plan(grid, raw, start_xy, goal_xy, robot_r=0.4, safe_d=1.5, weight=8.0, fallbacks=(1.0, 0.8, 0.65)):
    """Return (path_world, info). Coba robot_r dikecilkan bertahap kalau jalur tidak ketemu."""
    dist = clearance(grid, raw)
    for scale in fallbacks:
        cost = make_cost(dist, robot_r * scale, safe_d, weight)
        s = grid.to_cell(*start_xy)
        g = grid.to_cell(*goal_xy)
        if not (grid.inside(*s) and grid.inside(*g)):
            return None, {"reason": "start/goal di luar arena"}
        # robot boleh 'keluar' dari area yang barusan ter-inflate di sekitar posisinya
        if not np.isfinite(cost[s[1], s[0]]):
            rr = int(round(0.6 / grid.res))
            y0, y1, x0, x1 = max(0, s[1] - rr), s[1] + rr + 1, max(0, s[0] - rr), s[0] + rr + 1
            sub_d, sub_c = dist[y0:y1, x0:x1], cost[y0:y1, x0:x1]
            sub_c[(sub_d > 0) & ~np.isfinite(sub_c)] = 1.0 + weight
        if not np.isfinite(cost[g[1], g[0]]):
            g2 = _nearest_free(cost, g, int(round(1.0 / grid.res)))
            if g2 is None:
                continue
            g = g2
        cells = astar(cost, s, g)
        if cells:
            pw = [grid.to_world(ix, iy) for ix, iy in cells]
            pw[0] = tuple(start_xy)
            return smooth(pw, grid, cost), {"scale": scale, "cells": len(cells)}
    return None, {"reason": "tidak ada jalur"}


def densify(route, spacing, catmull_rom):
    """Titik rute halus (spline) diambil tiap `spacing` meter; titik terakhir selalu ikut."""
    pts = catmull_rom(route, step=0.1)
    out, acc = [pts[0]], 0.0
    for a, b in zip(pts[:-1], pts[1:]):
        acc += math.dist(a, b)
        if acc >= spacing:
            out.append(b)
            acc = 0.0
    if math.dist(out[-1], pts[-1]) > 0.3:
        out.append(pts[-1])
    else:
        out[-1] = pts[-1]
    return out


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def pure_pursuit(path, p, speed=0.5, look=0.9, w_max=1.5, slow_to=None):
    """p=(x,y,yaw). slow_to=(xe,ye): melambat mendekati titik akhir. Return (v, w)."""
    pts = np.array(path)
    i0 = int(np.argmin(np.hypot(pts[:, 0] - p[0], pts[:, 1] - p[1])))
    tgt = pts[-1]
    for k in range(i0, len(pts)):
        if math.hypot(pts[k, 0] - p[0], pts[k, 1] - p[1]) >= look:
            tgt = pts[k]
            break
    d = max(math.hypot(tgt[0] - p[0], tgt[1] - p[1]), 0.3)
    al = wrap(math.atan2(tgt[1] - p[1], tgt[0] - p[0]) - p[2])
    v = speed * max(0.35, 1.0 - abs(al) / 1.0)
    if slow_to is not None:
        v = min(v, max(0.15, 0.6 * math.dist(slow_to, p[:2])))
    return v, max(-w_max, min(w_max, 2.0 * v * math.sin(al) / d))
