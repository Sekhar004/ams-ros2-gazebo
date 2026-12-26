#!/usr/bin/env python3
"""Offline sanity checks (no ROS / Gazebo needed):
 1. Is every waypoint reachable for a 0.22 m radius robot on the ground-truth map?
 2. Does the wall-following explorer cover the arena without colliding?
"""
import math, os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src", "ams_simbot"))
from ams_simbot.wall_follower import WallFollower
from scipy import ndimage

R = os.path.join(os.path.dirname(__file__), "..", "src", "ams_simbot", "maps")
def load_pgm(p):
    with open(p, "rb") as f:
        assert f.readline().strip() == b"P5"
        w, h = map(int, f.readline().split()); f.readline()
        return np.frombuffer(f.read(), np.uint8).reshape(h, w)
img = load_pgm(os.path.join(R, "ams_arena.pgm")); H, W = img.shape
RES, OX, OY = 0.05, -5.5, -5.5
occ = img == 0
def w2c(x, y): return int(H - 1 - (y - OY) // RES), int((x - OX) // RES)

# ---- 1. reachability ----
dist = ndimage.distance_transform_edt(~occ) * RES
free = (dist >= 0.25) & (img == 254)
lab, _ = ndimage.label(free)
start = w2c(0, 0); print("start clearance %.2f m" % dist[start])
wps = [(0,0),(3.2,-3.8),(3.2,3.5),(-3.0,3.5),(-3.0,-3.5)]
labels = [lab[w2c(*p)] for p in wps]
print("waypoint labels (all must be equal & >0):", labels)
ok1 = len(set(labels)) == 1 and labels[0] > 0
for p in wps: print("  wp", p, "clearance %.2f" % dist[w2c(*p)])

# ---- 2. explorer ----
ctrl = WallFollower(seed=int(sys.argv[2]) if len(sys.argv) > 2 else 7)
x, y, th = 0.0, 0.0, 0.0
ang = np.arange(360) * math.radians(1.0)
seen = np.zeros_like(occ); coll = 0; was_touching = False
steps = int(sys.argv[1]) if len(sys.argv) > 1 else 15000; dt = 0.1
lidar_off = -0.064
rs = np.arange(0.12, 3.5, 0.025)
for k in range(steps):
    lx, ly = x + lidar_off * math.cos(th), y + lidar_off * math.sin(th)
    a = th + ang
    px = lx + np.outer(np.cos(a), rs); py = ly + np.outer(np.sin(a), rs)
    ci = np.clip((H - 1 - (py - OY) // RES).astype(int), 0, H - 1)
    cj = np.clip(((px - OX) // RES).astype(int), 0, W - 1)
    hit = occ[ci, cj]
    first = np.where(hit.any(1), hit.argmax(1), -1)
    ranges = np.where(first >= 0, rs[np.maximum(first, 0)], np.inf)
    for i in np.nonzero(first >= 0)[0]:
        seen[ci[i, first[i]], cj[i, first[i]]] = True
    v, w = ctrl.step(ranges, 0.0, math.radians(1.0), k*dt, (x, y))
    x += v * math.cos(th) * dt; y += v * math.sin(th) * dt; th += w * dt
    touching = dist[w2c(x, y)] < 0.17
    if touching and not was_touching: coll += 1
    was_touching = touching
    if k % 5000 == 4999:
        edge = occ & ~ndimage.binary_erosion(occ)
        # only boundary cells facing free space count
        facing = edge & ndimage.binary_dilation(img == 254, iterations=2)
        cov = (seen & facing).sum() / facing.sum()
        print(f"t={k*dt:5.0f}s  pos=({x:5.2f},{y:5.2f})  boundary coverage={cov*100:5.1f}%  contact_events={coll}")
print("RESULT reachability:", "PASS" if ok1 else "FAIL", "| contact events:", coll)
