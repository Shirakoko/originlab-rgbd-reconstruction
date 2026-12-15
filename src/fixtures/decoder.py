"""Short relative-depth fixture for media decoding and synchronization."""

import json
from pathlib import Path

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

from src.dataset.session import CAMERA, CONTRACT, DEPTH_META, FRAME_TABLE, SESSION, VIDEO, WORLD
from src.fixtures.media import ffmpeg

FPS, N = 60, 12
RGB_W, RGB_H = 192, 108
DEPTH_W, DEPTH_H = 112, 64


def _jsonl(path, rows):
    path.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")


def _rgb_frames(n, *, normal=False):
    yy, xx = np.meshgrid(np.arange(RGB_H), np.arange(RGB_W), indexing="ij")
    result = []
    for i in range(n):
        x = 24 + i * 5
        obj = (xx >= x) & (xx < x + 51) & (yy >= 23) & (yy < 86 - i)
        stripe = (yy >= 68) & (yy < 86) & ~obj
        if normal:
            image = np.stack(
                (np.where(obj, 224, np.where(stripe, 53, 120)),
                 np.where(obj, 78 + i * 4, np.where(stripe, 230, 100)),
                 np.where(obj, 90, np.where(stripe, 141, 226))), axis=-1,
            )
        else:
            ticks = stripe & (((xx + i * 3) % 22) < 6)
            image = np.stack(
                (np.where(obj, 236, np.where(ticks, 239, 24 + xx // 3)),
                 np.where(obj, 75 + yy, np.where(ticks, 196, 56 + yy)),
                 np.where(obj, 41, np.where(ticks, 74, 133 + xx // 4))), axis=-1,
            )
        result.append(image.astype(np.uint8))
    return np.stack(result).tobytes()


def _mp4(path, n, *, normal=False):
    ffmpeg("-y", "-f", "rawvideo", "-pix_fmt", "rgb24", "-s", f"{RGB_W}x{RGB_H}", "-r", FPS,
           "-i", "-", "-an", "-c:v", "libx264", "-threads", 1, "-bf", 2, "-g", N,
           "-pix_fmt", "yuv420p", "-crf", 14, path, stdin=_rgb_frames(n, normal=normal))


def _depth(path: Path, *, full_range: bool):
    yy, xx = np.meshgrid(np.arange(DEPTH_H), np.arange(DEPTH_W), indexing="ij")
    uv = np.full((DEPTH_H // 2, DEPTH_W // 2), 512, dtype="<u2").tobytes()
    result = []
    for i in range(N):
        x = 14 + i * 3
        obj = (xx >= x) & (xx < x + 30) & (yy >= 14) & (yy < 50)
        rel = np.where(obj, 0.018 + yy * 0.0012, 0.22 + 0.003 * xx + 0.002 * yy)
        q = np.log1p(_k(i) * rel) / np.log1p(_k(i))
        min_y, max_y = (0, 1023) if full_range else (64, 940)
        luma = np.rint(min_y + (max_y - min_y) * q)
        luma[:8] = max_y
        luma[-1] = min_y
        result.append(luma.astype("<u2").tobytes() + uv + uv)
    color_range = "pc" if full_range else "tv"
    range_param = "full" if full_range else "limited"
    ffmpeg("-y", "-f", "rawvideo", "-pix_fmt", "yuv420p10le", "-s", f"{DEPTH_W}x{DEPTH_H}",
           "-r", FPS, "-color_range", color_range, "-i", "-", "-an", "-c:v", "libx265", "-preset", "ultrafast",
           "-color_range", color_range, "-x265-params",
           f"lossless=1:bframes=2:pools=1:frame-threads=1:log-level=error:range={range_param}",
           "-f", "hevc", path, stdin=b"".join(result))


def _k(i):
    return 4000.0 if i < N // 2 else 2000.0


def build(root: Path, *, anomaly=False, full_range=False):
    if root.exists() and any(root.iterdir()):
        raise ValueError(f"Choose an empty fixture directory: {root}")
    for item in ("video", "depth", "tables", "telemetry"):
        (root / item).mkdir(parents=True, exist_ok=True)
    for name, data in {
        SESSION: {"fps": FPS, "synthetic": True, "fixture_frame_count": N, "sync_status": "fixture"},
        CONTRACT: {"fixture_pinhole": {"width": DEPTH_W, "height": DEPTH_H,
                                       "fx": 98.0, "fy": 98.2, "cx": 56.0, "cy": 32.0}},
        WORLD: {"fixture": True, "comment": "No proprietary data or world coordinate claims"},
    }.items():
        (root / name).write_text(json.dumps(data, indent=2), encoding="utf-8")
    depth_rows = [{"frame": i, "depth_transform": {"k": _k(i)}} for i in range(N)]
    if anomaly:
        depth_rows.append(depth_rows[4].copy())
        depth_rows.pop(2)
        depth_rows[0]["depth_transform"]["k"] = -1.0
    _jsonl(root / DEPTH_META, depth_rows)
    _jsonl(root / CAMERA, [{"frame": i, "qpc": 90000 + 200 * i + sample * 97}
                          for i in range(N) for sample in (0, 1)])
    rows = [
        {"frame": i, "fixture_x": i * 0.25, "fixture_y": float(np.sin(i * 0.3)),
         "fixture_z": 1.0 + i * 0.07, "fixture_pitch": -2.0, "fixture_yaw": i * 0.9,
         "fixture_roll": 0.0, "fixture_qpc": 90000 + 200 * i + 97}
        for i in range(N)
    ]
    if anomaly:
        rows[3]["fixture_x"] = float("inf")
    pq.write_table(pa.Table.from_pylist(rows), root / FRAME_TABLE)
    _mp4(root / VIDEO["rgb"], N)
    _mp4(root / VIDEO["normal"], N - int(anomaly), normal=True)
    _depth(root / VIDEO["depth"], full_range=full_range)
    return root
