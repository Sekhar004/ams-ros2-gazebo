"""Automatic waypoint selection from an occupancy grid (numpy only, no ROS imports).

Picks well-spread, safe goals (>= `clearance` metres from walls/unknown space) that are
reachable from the robot, orders them as a short tour and returns home at the end.
Used when the SLAM map is not aligned with hand-written coordinates.
"""
import math
from collections import deque
import numpy as np


def _dilate(mask, r):
    """Binary dilation by a disk of radius r cells (zero padded, no wrap-around)."""
    h, w = mask.shape
    out = np.zeros_like(mask)
    pad = np.pad(mask, r, constant_values=False)
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx * dx + dy * dy <= r * r:
                out |= pad[r + dy:r + dy + h, r + dx:r + dx + w]
    return out


def _bfs(ok, start):
    h, w = ok.shape
    d = np.full((h, w), -1, np.int32)
    d[start] = 0
    q = deque([start])
    while q:
        i, j = q.popleft()
        for di, dj in ((1, 0), (-1, 0), (0, 1), (0, -1)):
            a, b = i + di, j + dj
            if 0 <= a < h and 0 <= b < w and ok[a, b] and d[a, b] < 0:
                d[a, b] = d[i, j] + 1
                q.append((a, b))
    return d


def pick_waypoints(data, width, height, res, ox, oy, start_xy, n=5, clearance=0.4):
    """data: flat OccupancyGrid.data (row-major, row 0 = lowest y).
    Returns [(x, y, yaw), ...] in the map frame (last one = start position)."""
    g = np.asarray(data, dtype=np.int16).reshape(height, width)
    blocked = (g >= 50) | (g < 0)
    ok = ~_dilate(blocked, int(math.ceil(clearance / res)))
    si, sj = int((start_xy[1] - oy) / res), int((start_xy[0] - ox) / res)
    si, sj = min(max(si, 0), height - 1), min(max(sj, 0), width - 1)
    if not ok[si, sj]:                                   # snap to the nearest safe cell
        ci, cj = np.nonzero(ok)
        if ci.size == 0:
            return []
        k = int(np.argmin((ci - si) ** 2 + (cj - sj) ** 2))
        si, sj = int(ci[k]), int(cj[k])
    d0 = _bfs(ok, (si, sj))
    reach = d0 >= 0
    if reach.sum() < 50:
        return []
    chosen, maps = [], []
    dmin = np.where(reach, d0, -1).astype(np.int32)
    for _ in range(n):                                   # farthest-point sampling (geodesic)
        k = int(np.argmax(dmin))
        p = (k // width, k % width)
        if dmin[p] < int(1.5 / res):                     # nothing left that is far enough
            break
        dp = _bfs(ok, p)
        chosen.append(p), maps.append(dp)
        dmin = np.where(reach, np.minimum(dmin, np.where(dp >= 0, dp, 10 ** 6)), -1)
    # order as nearest-neighbour tour starting at the robot
    order, cur, left = [], d0, list(range(len(chosen)))
    while left:
        j = min(left, key=lambda t: cur[chosen[t]] if cur[chosen[t]] >= 0 else 10 ** 6)
        order.append(j), left.remove(j)
        cur = maps[j]
    pts = [(ox + (chosen[j][1] + 0.5) * res, oy + (chosen[j][0] + 0.5) * res) for j in order]
    pts.append((ox + (sj + 0.5) * res, oy + (si + 0.5) * res))        # go home
    out = []
    for k, (x, y) in enumerate(pts):
        nx, ny = pts[k + 1] if k + 1 < len(pts) else pts[0]
        yaw = math.atan2(ny - y, nx - x) if (nx, ny) != (x, y) else 0.0
        out.append((round(x, 2), round(y, 2), round(yaw, 2)))
    return out
