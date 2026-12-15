"""Generate an asymmetric, metric RGB-D calibration session; no Origin Lab data."""

import json

import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq

from src.dataset.session import CONTRACT, DEPTH_META, FRAME_TABLE, SESSION, VIDEO, WORLD
from src.fixtures.media import ffmpeg

W, H, FX, FY, CX, CY, FRAMES = 192, 120, 140., 146., 83., 57., 3
ID = "metric-calibration-v1"


def build(root):
    if root.exists() and any(root.iterdir()):
        raise ValueError(f"Choose an empty fixture directory: {root}")
    for sub in ("video", "depth", "tables", "telemetry"):
        (root / sub).mkdir(parents=True, exist_ok=True)
    for name, obj in {
        SESSION: {"synthetic": True, "fixture_id": ID, "fps": 60, "count": FRAMES},
        CONTRACT: {"depth_K": [[FX, 0, CX], [0, FY, CY], [0, 0, 1]], "w": W, "h": H,
                   "near_plane_cm": 800, "fixture_rule": "normalized depth = axial metres / 8"},
        WORLD: {"fixture_id": ID, "native_world": "north,east,up (LH)",
                "native_camera": "forward,right,up (LH)", "matrix": "flat W2C column-major, column vectors, centimetres"},
    }.items():
        (root / name).write_text(json.dumps(obj, indent=2), encoding="utf-8")
    (root / DEPTH_META).write_text("".join(json.dumps({"id": i, "Klog": 4000}) + "\n" for i in range(FRAMES)),
                                  encoding="utf-8")
    y, x = np.indices((H, W))
    wall = ((x // 12 + y // 12) % 2).astype(bool)
    left = (x >= 20) & (x < 61) & (y >= 25) & (y < 76)
    right = (x >= 113) & (x < 156) & (y >= 70) & (y < 96)
    sky = y < 9
    d = np.where(left, 2., np.where(right, 3., 4.))
    rgb = np.zeros((H, W, 3), np.uint8)
    rgb[:] = [64, 86, 108]
    rgb[wall], rgb[left], rgb[right], rgb[sky] = [90, 115, 136], [242, 105, 40], [40, 204, 210], [19, 27, 39]
    # All visible patches are fronto-parallel and face the camera (-forward).
    normals = np.zeros_like(rgb)
    normals[:] = [0, 128, 128]  # native world -X (south); RGB UNORM XYZ
    for name, image in (("rgb", rgb), ("normal", normals)):
        ffmpeg("-y", "-f", "rawvideo", "-s", f"{W}x{H}", "-r", 60, "-pix_fmt", "rgb24", "-i", "-",
               "-c:v", "libx264rgb", "-threads", 1, "-crf", 0, root / VIDEO[name], stdin=image.tobytes() * FRAMES)
    code = np.rint(64 + 876 * np.log1p(4000 * d / 8) / np.log1p(4000)).astype("<u2")
    code[sky] = 940
    chroma = np.full((H // 2, W // 2), 512, dtype="<u2").tobytes()
    ffmpeg("-y", "-f", "rawvideo", "-s", f"{W}x{H}", "-r", 60, "-pix_fmt", "yuv420p10le", "-color_range", "tv",
           "-i", "-", "-c:v", "libx265", "-preset", "ultrafast", "-color_range", "tv", "-x265-params",
           "range=limited:lossless=1:pools=1:frame-threads=1:log-level=error", "-f", "hevc", root / VIDEO["depth"],
           stdin=(code.tobytes() + chroma * 2) * FRAMES)
    # Frames are separate calibration scenes, not a fusion sequence. Camera looks north (+native X).
    # Its ENU position is (1 + i/4, 2, 1.5) m; native W2C translation is -camera center in cm.
    rows = []
    for i in range(FRAMES):
        w2c = np.eye(4)
        w2c[:3, 3] = [-200., -(100 + 25 * i), -150.]
        rows.append({"id": i, "view_cm": w2c.ravel(order="F").tolist()})
    pq.write_table(pa.Table.from_pylist(rows), root / FRAME_TABLE)
