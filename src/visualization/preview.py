"""Internal-evaluation contact sheets and native camera position plots."""

from pathlib import Path

import cv2
import numpy as np

from src.dataset.session import Frame, SessionReader


def write_png(path: Path, bgr: np.ndarray):
    ok, encoded = cv2.imencode(".png", bgr)
    if not ok:
        raise OSError(f"Cannot encode {path}")
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(encoded.tobytes())


def label(canvas, msg, point, *, scale=0.55, color=(226, 233, 238)):
    cv2.putText(canvas, msg, point, cv2.FONT_HERSHEY_SIMPLEX, scale, color, 1, cv2.LINE_AA)


def depth_preview(frame: Frame):
    depth = frame.depth
    valid = depth.valid & np.isfinite(depth.relative)
    image = np.zeros(depth.valid.shape, dtype=np.uint8)
    if valid.any():
        low, high = np.percentile(depth.relative[valid], (2, 98))
        if high > low:
            image[valid] = np.clip((depth.relative[valid] - low) * (255 / (high - low)), 0, 255)
    else:
        low = high = None
    colors = cv2.applyColorMap(image, cv2.COLORMAP_TURBO)
    colors[~valid] = 0
    return colors, (None if low is None else float(low), None if high is None else float(high))


def _tile(canvas, bgr, x, title, subtitle):
    label(canvas, title, (x, 64), scale=0.65)
    label(canvas, subtitle, (x, 87), scale=0.45)
    h, w = bgr.shape[:2]
    factor = min(384 / w, 218 / h)
    w, h = max(1, round(w * factor)), max(1, round(h * factor))
    small = cv2.resize(bgr, (w, h), interpolation=cv2.INTER_AREA if factor < 1 else cv2.INTER_NEAREST)
    left, top = x + (384 - w) // 2, 100 + (218 - h) // 2
    canvas[top:top+h, left:left+w] = small


def contact_sheet(frame: Frame, output: Path, *, synthetic: bool = False) -> dict:
    depth, (low, high) = depth_preview(frame)
    canvas = np.full((334, 1200, 3), (26, 21, 18), np.uint8)
    source_label = "SYNTHETIC FIXTURE" if synthetic else "ORIGIN LAB v0.4.0 | INTERNAL EVALUATION"
    label(canvas, f"{source_label}   |   frame {frame.index}   |   nominal t = {frame.nominal_seconds:.6f} s",
          (16, 30), scale=0.67)
    _tile(canvas, cv2.cvtColor(frame.rgb, cv2.COLOR_RGB2BGR), 16, "RGB / pre-HUD", "Decoded RGB24")
    bounds = "No valid depth" if low is None else f"P02-P98: {low:.5g} to {high:.5g}; black = invalid"
    _tile(canvas, depth, 408, "Relative depth", bounds)
    _tile(canvas, cv2.cvtColor(frame.normal_rgb, cv2.COLOR_RGB2BGR), 800, "Normal buffer",
          "Encoded RGB24; vector mapping unverified")
    write_png(output, canvas)
    return {
        "frame_index": frame.index, "nominal_seconds": frame.nominal_seconds,
        "timing": {key: {"ordinal": t.index, "pts": t.pts, "time_base": str(t.time_base) if t.time_base else None,
                         "pts_seconds": t.pts_seconds, "corrupt": t.corrupt} for key, t in frame.timings.items()},
        "depth": {"shape_hw": list(frame.depth.luma.shape), "k": frame.depth.k, "preview_relative_p02_p98": [low, high],
                  "invalid_pixels": int((~frame.depth.valid).sum()), "metric_enabled": frame.depth.metric_cm is not None},
        "pose": None if frame.pose is None else {
            "position": frame.pose.position.tolist(), "euler": frame.pose.euler.tolist(),
            "euler_fields": frame.pose.euler_fields, "position_unit": frame.pose.position_unit,
            "euler_unit": frame.pose.euler_unit, "world_axes": frame.pose.world_axes,
            "angle_convention": frame.pose.angle_convention, "qpc": frame.pose.qpc,
        },
    }


def trajectory(session: SessionReader, output: Path, *, synthetic: bool = False) -> int:
    indices, points = [], []
    for index in sorted(session.pose_rows.rows):
        if session.expected_frames is not None and index >= session.expected_frames:
            continue
        pose = session.get_camera_pose(index)
        if pose is not None:
            indices.append(index)
            points.append(pose.position)
    unit = session.config["pose"].get("position_unit") or "units unverified"
    canvas = np.full((340, 1100, 3), (26, 21, 18), np.uint8)
    prefix = "SYNTHETIC FIXTURE | " if synthetic else ""
    label(canvas, f"{prefix}Native camera trajectory | {unit} | {len(points)} valid poses", (18, 31), scale=0.65)
    if not points:
        label(canvas, "No valid camera poses", (18, 75))
        write_png(output, canvas)
        return 0
    values = np.stack(points)
    step = max(1, (len(points) + 11999) // 12000)
    samples = list(range(0, len(points), step))
    if samples[-1] != len(points) - 1:
        samples.append(len(points) - 1)
    time = np.array(indices)
    colors = cv2.applyColorMap(np.linspace(0, 255, len(samples)).astype(np.uint8)[:, None], cv2.COLORMAP_VIRIDIS)
    for j, (a, b, title) in enumerate([(0, 1, "X / Y"), (0, 2, "X / Z"), (1, 2, "Y / Z")]):
        low = values[:, [a, b]].min(axis=0)
        high = values[:, [a, b]].max(axis=0)
        span = float(max(high - low))
        xy = (values[samples][:, [a, b]] - (low + high) / 2) / (span or 1.0)
        xy[:, 1] *= -1
        left = 18 + j * 360
        cv2.rectangle(canvas, (left, 80), (left + 342, 311), (63, 57, 51), 1)
        coords = np.rint(xy * 200 + [left + 171, 195]).astype(int)
        label(canvas, title, (left, 69), scale=0.55)
        for i, (x, y) in enumerate(coords):
            color = tuple(map(int, colors[i, 0]))
            if i and time[samples[i]] - time[samples[i - 1]] == samples[i] - samples[i - 1]:
                cv2.line(canvas, tuple(coords[i - 1]), (x, y), color, 1, cv2.LINE_AA)
            if len(coords) <= 12000:
                cv2.circle(canvas, (x, y), 2, color, -1, cv2.LINE_AA)
    label(canvas, "Purple to yellow = time order; no interpolation across missing pose IDs.", (18, 331), scale=0.45)
    write_png(output, canvas)
    return len(points)
