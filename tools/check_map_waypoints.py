#!/usr/bin/env python3
"""Pre-flight check: are all mission waypoints reachable on a given map for the Waffle Pi (radius 0.22 m)?
Usage: python3 tools/check_map_waypoints.py [map.yaml] [config/waypoints.yaml]"""
import os, sys
import numpy as np, yaml
from scipy import ndimage

H = os.path.dirname(os.path.abspath(__file__))
my = sys.argv[1] if len(sys.argv) > 1 else os.path.join(H, "..", "src", "ams_simbot", "maps", "ams_arena_slam.yaml")
wy = sys.argv[2] if len(sys.argv) > 2 else os.path.join(H, "..", "src", "ams_simbot", "config", "waypoints.yaml")
m = yaml.safe_load(open(my))
with open(os.path.join(os.path.dirname(my), m["image"]), "rb") as f:
    f.readline(); l = f.readline()
    while l.startswith(b"#"): l = f.readline()
    w, h = map(int, l.split()); f.readline()
    img = np.frombuffer(f.read(), np.uint8).reshape(h, w)
res, ox, oy = m["resolution"], m["origin"][0], m["origin"][1]
occ, free = img < 50, img > 240
dist = ndimage.distance_transform_edt(~occ) * res
lab, _ = ndimage.label(free & (dist >= 0.25))
wp = yaml.safe_load(open(wy))["waypoint_mission"]["ros__parameters"]["waypoints"]
pts = [(0.0, 0.0)] + [(wp[i], wp[i + 1]) for i in range(0, len(wp) - 2, 3)]
labels, allok = [], True
for x, y in pts:
    i, j = int(h - 1 - (y - oy) // res), int((x - ox) // res)
    inside = 0 <= i < h and 0 <= j < w
    L = int(lab[i, j]) if inside else 0
    c = float(dist[i, j]) if inside else 0.0
    labels.append(L)
    print(f"  ({x:5.1f},{y:5.1f})  clearance {c:4.2f} m  region {L}  {'OK' if L > 0 else 'BLOCKED / UNKNOWN'}")
    allok &= L > 0
print("RESULT:", "ALL WAYPOINTS REACHABLE" if allok and len(set(labels)) == 1 else "PROBLEM - pick other waypoints or use  waypoints:=auto")
