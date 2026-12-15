"""Synchronized native RGB, axial depth, and first-hit TSDF previews."""

import csv

import cv2
import numpy as np
import open3d as o3d

from src.reconstruction.session_cloud import metric_depth
from src.visualization.preview import label, write_png

TITLES = ("Original RGB", "Observed depth", "Mesh depth", "Mesh - observed")


def load_poses(path, start, stop):
    with path.open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    if [int(row["frame"]) for row in rows] != list(range(start, stop)):
        raise ValueError("Review requires exactly one ordered pose per selected frame")
    poses = np.array([[[float(row[f"t{i}{j}"]) for j in range(4)] for i in range(4)] for row in rows])
    if not np.isfinite(poses).all() or not np.allclose(poses[:, 3], [0, 0, 0, 1]):
        raise ValueError("Invalid saved camera trajectory")
    return poses


def local_rays(intr, center):
    v, u = np.indices((intr.height, intr.width), dtype=np.float32)
    pixels = np.stack([u + center, v + center, np.ones_like(u)], axis=-1)
    return pixels @ np.linalg.inv(intr.K).T


def cast_depth(scene, rays, pose):
    directions = rays @ pose[:3, :3].T
    origins = np.broadcast_to(pose[:3, 3], directions.shape)
    rays_world = np.concatenate([origins, directions], axis=-1).astype(np.float32)
    return scene.cast_rays(o3d.core.Tensor(rays_world))["t_hit"].numpy()


def depth_image(z, valid, limits):
    lo, hi = limits
    scaled = np.where(valid, np.clip((z - lo) / (hi - lo), 0, 1), 0)
    bgr = cv2.applyColorMap(np.rint(scaled * 255).astype(np.uint8), cv2.COLORMAP_TURBO)
    bgr[~valid] = 0
    return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)


def residual_image(observed, predicted, valid, hit, limit):
    both = valid & hit
    d = np.zeros(observed.shape, np.float32)
    d[both] = np.clip((predicted[both] - observed[both]) / limit, -1, 1)
    # Blue = mesh closer; orange = farther; grey = near zero.
    base = np.array([225, 225, 225])
    endpoint = np.where(d[..., None] < 0, [46, 108, 224], [224, 86, 32])
    rgb = np.rint(base + np.abs(d[..., None]) * (endpoint - base)).astype(np.uint8)
    rgb[~valid] = 0
    rgb[valid & ~hit] = [190, 65, 180]
    return rgb


def _panels(rgb, z, valid, pose, directions, scene, limits, tolerance):
    valid = valid & np.isfinite(z) & (z > 0)
    projected = cast_depth(scene, directions, pose)
    hit = np.isfinite(projected) & (projected > 0)
    if rgb is None:
        rgb = np.zeros((*z.shape, 3), np.uint8)
        label(rgb, "No RGB stream", (6, max(12, len(rgb) // 2)), scale=.35)
    return (rgb, depth_image(z, valid, limits), depth_image(projected, hit, limits),
            residual_image(z, projected, valid, hit, tolerance))


def panels(reader, index, pose, directions, scene, limits, tolerance):
    _, z, valid = metric_depth(reader, index, reader.get_camera_intrinsics())
    rgb = None
    pts_seconds = None
    if reader.media["rgb"].path.is_file():
        rgb = reader.get_rgb(index)
        timing = reader.media["rgb"].get(index)[0]
        if timing.corrupt:
            raise ValueError(f"RGB frame {index} was flagged corrupt")
        pts_seconds = timing.pts_seconds
    return _panels(rgb, z, valid, pose, directions, scene, limits, tolerance), pts_seconds


def contact_sheet(observations, sequence, scene, limits, tolerance, title, path):
    directions = local_rays(sequence.intr, sequence.center)
    w, h, pad, header = 262, 153, 14, 106
    canvas = np.full((header + (h+34)*len(observations) + 12, (w+pad)*4+pad, 3), (24, 21, 19), np.uint8)
    label(canvas, title, (pad, 28), scale=.69)
    label(canvas, f"Axial Z: {limits[0]:g} to {limits[1]:g} m (black = invalid or no hit);  "
          f"residual +/-{tolerance:g} m (blue closer, orange farther, purple no mesh hit).", (pad, 52), scale=.48)
    label(canvas, "Residual includes moving objects from the original video; it is not a static-only score.",
          (pad, 74), scale=.48)
    for col, name in enumerate(TITLES):
        label(canvas, name, (pad + col*(w+pad), 99), scale=.52)
    for row, (index, data) in enumerate(observations.items()):
        tiles = _panels(*data, sequence.poses[index], directions, scene, limits, tolerance)
        y = header + row*(h+34)
        for col, image in enumerate(tiles):
            ih, iw = image.shape[:2]
            scale = min(w/iw, h/ih)
            dw, dh = max(1, round(iw*scale)), max(1, round(ih*scale))
            x = pad + col*(w+pad) + (w-dw)//2
            top = y + (h-dh)//2
            bgr = cv2.cvtColor(image, cv2.COLOR_RGB2BGR)
            canvas[top:top+dh, x:x+dw] = cv2.resize(bgr, (dw, dh), interpolation=cv2.INTER_NEAREST)
        label(canvas, f"Frame {index:06d} | nominal t = {float(index / sequence.reader.fps):.3f} s",
              (pad, y+h+20), scale=.48)
    write_png(path, canvas)
