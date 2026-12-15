"""Render a continuous metric RGB-D fixture, optionally delivering stable instance IDs."""

import json
from pathlib import Path

import cv2
import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
import yaml

from src.dataset.session import CONTRACT, DEPTH_META, FRAME_TABLE, SESSION, VIDEO, WORLD
from src.fixtures.media import ffmpeg

FIXTURE = "continuous-rgbd-v1"
W, H, FPS = 160, 96, 30
K = np.array([[122., 0, 74.], [0, 124., 46.], [0, 0, 1.]])
# Finite axis-aligned rectangles; min=max on the normal axis. Units: ENU metres.
STATIC = [
    ([-7, -2, 0], [7, 6, 0]),         # floor
    ([-6, 5.8, 0], [6, 5.8, 3.1]),    # back wall
    ([-1.25, 3.5, .32], [-.55, 3.5, 1.85]),
    ([.83, 4.2, .2], [1.64, 4.2, 1.1]),
]
PALETTE = np.uint8([[103, 124, 92], [108, 135, 161], [238, 153, 52], [46, 186, 180], [224, 39, 85]])


def camera(i):
    yaw = -.14 + .003 * i
    c, s = np.cos(yaw), np.sin(yaw)
    t = np.eye(4)
    t[:3, :3] = [[c, 0, s], [-s, 0, c], [0, -1, 0]]
    t[:3, 3] = [-1.1 + .022 * i, .12 * np.sin(i / 25), 1.25 + .05 * np.sin(i / 19)]
    return t, yaw


def actor(i):
    x = -1.1 + .022 * i + .67 * np.sin(.19 * i + 1)
    y = 2.15 + .34 * np.sin(.24 * i)
    return [x - .16, y, .73], [x + .16, y, 1.32]


def render(i, rays):
    t, _ = camera(i)
    origin = t[:3, 3]
    directions = rays @ t[:3, :3].T  # non-unit rays: intersection parameter = axial Z
    z = np.full((H, W), np.inf)
    ids = np.zeros((H, W), np.uint8)
    rgb = np.full((H, W, 3), [30, 43, 59], np.uint8)
    normals = np.zeros_like(rgb)
    for idx, (lo, hi) in enumerate([*STATIC, actor(i)]):
        lo, hi = np.array(lo), np.array(hi)
        axis = np.flatnonzero(lo == hi).item()
        ray = directions[..., axis]
        distance = np.divide(lo[axis] - origin[axis], ray, where=abs(ray) > 1e-10,
                             out=np.full_like(ray, -1))
        hit = origin + distance[..., None] * directions
        keep = (distance > 0) & (distance < z) & (hit >= lo - 1e-9).all(2) & (hit <= hi + 1e-9).all(2)
        z[keep], ids[keep] = distance[keep], idx + 1
        checker = np.floor(hit[keep] * 3).astype(int).sum(1) % 2
        rgb[keep] = PALETTE[idx] - (checker[:, None] * 18).astype(np.uint8)
        normals[keep] = [128, 128, 255] if axis == 2 else [128, 0, 128]
    return z, ids, rgb, normals


def build(root, *, instances=False, count=100):
    if count < 2 or (root.exists() and any(root.iterdir())):
        raise ValueError("Need >=2 frames and a new/empty fixture directory")
    for sub in ("depth", "video", "telemetry", "tables"):
        (root / sub).mkdir(parents=True, exist_ok=True)
    schema = yaml.safe_load((Path(__file__).resolve().parents[2] / "configs/sequence.yaml").read_text("utf-8"))
    if instances:
        (root / "instances").mkdir()
        schema["dynamics"] = dict(source="instance_masks", evidence="Renderer ID buffer in depth pixel coordinates",
                                  pattern="instances/{frame:06d}.png", static_ids=[1, 2, 3, 4], dynamic_ids=[5])
    (root / "reconstruction.yaml").write_text(yaml.safe_dump(schema, sort_keys=False), encoding="utf-8")
    for name, obj in {
        SESSION: dict(synthetic=True, fixture_id=FIXTURE, fps=FPS, count=count),
        CONTRACT: dict(K=K.tolist(), w=W, h=H, near_plane_cm=1000),
        WORLD: dict(world="local ENU metres", camera="RDF", native_view="row-major W2C in cm"),
    }.items():
        (root / name).write_text(json.dumps(obj, indent=2), encoding="utf-8")
    v, u = np.indices((H, W))
    rays = np.stack(((u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones_like(u)), -1)
    chroma = np.full((H // 2, W // 2), 512, dtype="<u2").tobytes() * 2
    buffers = {k: bytearray() for k in VIDEO}
    rows = []
    with (root / DEPTH_META).open("w", encoding="utf-8") as meta:
        for i in range(count):
            z, ids, rgb, normals = render(i, rays)
            code = np.full((H, W), 940, "<u2")
            ok = np.isfinite(z)
            code[ok] = np.rint(64 + 876 * np.log1p(4000 * z[ok] / 10) / np.log1p(4000))
            buffers["depth"].extend(code.tobytes() + chroma)
            buffers["rgb"].extend(rgb.tobytes())
            buffers["normal"].extend(normals.tobytes())
            if instances and not cv2.imwrite(str(root / f"instances/{i:06d}.png"), ids):
                raise OSError(f"Failed to write mask {i}")
            t, yaw = camera(i)
            view = np.linalg.inv(t)
            view[:3, 3] *= 100
            rows.append(dict(id=i, view_cm=view.ravel().tolist(), east=t[0, 3], north=t[1, 3],
                             up=t[2, 3], az=-yaw, ay=0., ax=-np.pi / 2))
            meta.write(json.dumps(dict(id=i, Klog=4000)) + "\n")
    pq.write_table(pa.Table.from_pylist(rows), root / FRAME_TABLE)
    raw = ("-y", "-f", "rawvideo", "-s", f"{W}x{H}", "-r", FPS)
    for key in ("rgb", "normal"):
        ffmpeg(*raw, "-pix_fmt", "rgb24", "-i", "-", "-c:v", "libx264rgb", "-threads", 1, "-crf", 0,
               root / VIDEO[key], stdin=bytes(buffers[key]))
    ffmpeg(*raw, "-pix_fmt", "yuv420p10le", "-color_range", "tv", "-i", "-", "-c:v", "libx265",
           "-preset", "ultrafast", "-color_range", "tv", "-x265-params",
           "range=limited:lossless=1:pools=1:frame-threads=1:log-level=error", "-f", "hevc",
           root / VIDEO["depth"], stdin=bytes(buffers["depth"]))
