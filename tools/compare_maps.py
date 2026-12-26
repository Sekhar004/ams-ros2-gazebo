#!/usr/bin/env python3
"""Quantitative map evaluation: SLAM map vs ground-truth map.
Reports precision / recall / F1 of occupied cells (tolerance 0.10 m) and saves a PNG.
Usage: python3 tools/compare_maps.py ~/ams_maps/ams_slam_map.yaml
"""
import os, sys
import numpy as np, yaml
from scipy import ndimage
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
GT = os.path.join(HERE, "..", "src", "ams_simbot", "maps", "ams_arena.yaml")
TOL = 0.10


def load(yaml_path):
    y = yaml.safe_load(open(os.path.expanduser(yaml_path)))
    img_path = os.path.join(os.path.dirname(os.path.expanduser(yaml_path)), y["image"])
    with open(img_path, "rb") as f:
        assert f.readline().strip() == b"P5", "need a binary PGM map"
        line = f.readline()
        while line.startswith(b"#"):
            line = f.readline()
        w, h = map(int, line.split()); f.readline()
        img = np.frombuffer(f.read(), np.uint8).reshape(h, w)
    occ_ys, occ_xs = np.nonzero(img < int(255 * (1 - y.get("occupied_thresh", 0.65))))
    res, ox, oy = y["resolution"], y["origin"][0], y["origin"][1]
    X = ox + (occ_xs + 0.5) * res
    Y = oy + (h - 1 - occ_ys + 0.5) * res
    return np.c_[X, Y], img, y


def rasterise(pts, res=0.05, half=6.0):
    n = int(2 * half / res)
    g = np.zeros((n, n), bool)
    j = ((pts[:, 0] + half) / res).astype(int); i = ((pts[:, 1] + half) / res).astype(int)
    m = (j >= 0) & (j < n) & (i >= 0) & (i < n)
    g[i[m], j[m]] = True
    return g, res


def main():
    slam_yaml = sys.argv[1] if len(sys.argv) > 1 else "maps/ams_arena_slam.yaml"
    gt_pts, gt_img, _ = load(GT)
    sl_pts, sl_img, _ = load(slam_yaml)
    g_gt, res = rasterise(gt_pts); g_sl, _ = rasterise(sl_pts)
    d_gt = ndimage.distance_transform_edt(~g_gt) * res      # distance to nearest GT obstacle
    d_sl = ndimage.distance_transform_edt(~g_sl) * res
    precision = float((d_gt[g_sl] <= TOL).mean())           # SLAM obstacles that really exist
    recall = float((d_sl[g_gt] <= TOL).mean())              # real obstacles that SLAM found
    f1 = 2 * precision * recall / max(precision + recall, 1e-9)
    print(f"Map accuracy (tolerance {TOL*100:.0f} cm):")
    print(f"  precision = {precision*100:5.1f} %   (mapped walls that are real)")
    print(f"  recall    = {recall*100:5.1f} %   (real walls that were mapped)")
    print(f"  F1 score  = {f1*100:5.1f} %")
    fig, ax = plt.subplots(1, 3, figsize=(15, 5))
    ax[0].imshow(gt_img, cmap="gray"); ax[0].set_title("Ground truth")
    ax[1].imshow(sl_img, cmap="gray"); ax[1].set_title("SLAM map (slam_toolbox)")
    ov = np.zeros(g_gt.shape + (3,)); ov[g_gt] = (0, 0.6, 0); ov[g_sl] = (1, 0, 0); ov[g_gt & g_sl] = (1, 1, 0)
    ax[2].imshow(ov[::-1]); ax[2].set_title(f"Overlay  F1={f1*100:.1f}%  (green=GT only, red=SLAM only, yellow=both)")
    for a in ax: a.axis("off")
    out = os.path.expanduser("~/ams_results"); os.makedirs(out, exist_ok=True)
    plt.tight_layout(); plt.savefig(f"{out}/map_comparison.png", dpi=150)
    print(f"figure -> {out}/map_comparison.png")


if __name__ == "__main__":
    main()
