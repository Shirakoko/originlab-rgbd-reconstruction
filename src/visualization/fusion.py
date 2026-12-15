"""Common-scale orthographic views of the saved PLY files and camera paths."""

import csv
from itertools import product

import cv2
import numpy as np
import open3d as o3d

from src.visualization.preview import write_png


def comparison_image(runs, path):
    w, h = 360, 212
    img = np.full((90 + h * 2, w * len(runs), 3), (34, 29, 24), np.uint8)
    def label(s, x, y, size=.48):
        cv2.putText(img, s, (x, y), cv2.FONT_HERSHEY_SIMPLEX, size, (229, 233, 235), 1, cv2.LINE_AA)
    label("Static scene / common scale" + ("  [synthetic]" if runs[0][1]["synthetic"] else ""), 10, 24, .59)
    label("Orange: camera path (white: end)", 10, 47)
    tracks, bounds = [], []
    for out, r in runs:
        with (out / "trajectory.csv").open(encoding="utf-8") as f:
            track = np.array([[float(row[k]) for k in ("east_m", "north_m", "up_m")] for row in csv.DictReader(f)])
        tracks.append(track)
        bounds.extend([track, np.array(list(product(*zip(r["aabb_m"]["min"], r["aabb_m"]["max"]))))])
    for j, (right, up, name) in enumerate([([.94, .342, 0], [-.14, .385, .912], "Oblique"),
                                           ([1, 0, 0], [0, 1, 0], "Top / E right, N up")]):
        b = np.array([right, -np.array(up)], dtype=float)
        b /= np.linalg.norm(b, axis=1)[:, None]
        box = np.concatenate(bounds) @ b.T
        middle = (box.max(0) + box.min(0)) / 2
        scale = min(np.array([w-25, h-42]) / np.maximum(np.ptp(box, axis=0), 1e-9))
        for col, ((out, r), track) in enumerate(zip(runs, tracks)):
            x, y = col*w, 84 + h*j
            def pix(p):
                return np.rint((p @ b.T - middle) * scale + [x+w/2, y+h/2+7]).astype(int)
            cloud = o3d.io.read_point_cloud(str(out / "static.ply"))
            pts = np.asarray(cloud.points)
            uv = pix(pts)
            order = np.argsort(pts @ np.cross(b[1], b[0]))
            img[uv[order, 1], uv[order, 0]] = (np.asarray(cloud.colors)[order, ::-1]*255 if cloud.has_colors() else 195)
            path_px = pix(track).astype(np.int32)
            cv2.polylines(img, [path_px], False, (40, 158, 250), 2, cv2.LINE_AA)
            cv2.circle(img, path_px[-1], 2, (250, 250, 250), -1)
            if j == 0:
                label(f"{r['frames']} frames  /  {len(pts):,} points", x+10, y-12, .54)
            label(name, x+10, y+15, .44)
    write_png(path, img)
