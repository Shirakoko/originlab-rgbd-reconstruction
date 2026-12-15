"""Full ordinal/clock scan and configurable pixel validation."""

import csv
from dataclasses import dataclass, field
from fractions import Fraction
from itertools import islice, zip_longest
from pathlib import Path

import av
import numpy as np

from src.dataset.session import SessionReader
from src.decoders.video import FrameTiming


@dataclass
class StreamAudit:
    frames: int = 0
    missing_pts: int = 0
    nonincreasing_pts: int = 0
    first_pts_seconds: float | None = None
    pts_off_grid: int = 0
    max_grid_delta_seconds: float = 0.0
    corrupt_frames: int = 0
    bad_depth_bit_depth: int = 0
    decoded_shapes: set = field(default_factory=set)
    pixel_formats: set = field(default_factory=set)
    color_range_codes: set = field(default_factory=set)
    decode_error: str | None = None
    _origin: tuple[int, Fraction] | None = None
    _prev: Fraction | None = None

    def add(self, t: FrameTiming, frame, fps: Fraction):
        self.frames += 1
        self.corrupt_frames += int(t.corrupt)
        self.decoded_shapes.add((frame.width, frame.height))
        self.pixel_formats.add(frame.format.name)
        self.color_range_codes.add(int(frame.color_range))
        if t.pts is None or t.time_base is None:
            self.missing_pts += 1
            return
        seconds = t.pts * t.time_base
        if self._origin is None:
            self._origin = (t.index, seconds)
            self.first_pts_seconds = float(seconds)
        if self._prev is not None and seconds <= self._prev:
            self.nonincreasing_pts += 1
        self._prev = seconds
        first_index, first_seconds = self._origin
        delta = abs(seconds - first_seconds - (t.index - first_index) / fps)
        tolerance = min(t.time_base, Fraction(1, 2) / fps)
        self.pts_off_grid += int(delta > tolerance)
        self.max_grid_delta_seconds = max(float(delta), self.max_grid_delta_seconds)

    def result(self):
        return {
            **{k: v for k, v in vars(self).items() if not k.startswith("_") and not isinstance(v, set)},
            "decoded_shapes_wh": sorted(self.decoded_shapes), "pixel_formats": sorted(self.pixel_formats),
            "color_range_codes": sorted(self.color_range_codes),
        }


def _scan(source, stat: StreamAudit, fps: Fraction, *, depth: bool):
    try:
        for timing, frame in source.iter_frames():
            stat.add(timing, frame, fps)
            if depth:
                stat.bad_depth_bit_depth += int(frame.format.components[0].bits != 10)
            yield timing, frame
    except (av.FFmpegError, OSError, ValueError) as exc:
        stat.decode_error = str(exc)


def _row_counts(index, count: int):
    missing = (i for i in range(count) if i not in index.rows)
    return {
        "rows": index.record_count, "missing_or_ambiguous_ids": count - sum(i < count for i in index.rows),
        "first_missing_or_ambiguous_ids": list(islice(missing, 12)), "duplicate_ids": len(index.duplicate_ids),
        "out_of_range_ids": sum(i >= count for i in index.rows.keys() | index.duplicate_ids),
    }


def audit(session: SessionReader, timing_csv: Path, *, depth_step: int = 120) -> dict:
    if depth_step < 1:
        raise ValueError("depth_step must be at least 1")
    issues, limitations = [], [
        "Visual content offsets cannot be ruled out by ordinal and container/nominal timing checks alone.",
        "Normal encoding is unverified: vectors and invalid pixels are not interpreted.",
    ]
    names = list(session.media)
    media = {name: StreamAudit() for name in names}
    depths, poses = session.depth_rows, session.pose_rows
    known_count = session.expected_frames
    stats = {
        "step": depth_step, "sampled_frames": 0, "pixels": 0, "masked_far_sky": 0,
        "all_invalid_frames": 0, "nonfinite_declared_valid": 0, "finite_outside_relative_range": 0,
        "relative_min": None, "relative_max": None, "invalid_transform_rows": 0,
        "observed_k_min": None, "observed_k_max": None,
    }
    try:
        intrinsics = session.get_camera_intrinsics()
        if not intrinsics.pixel_convention:
            limitations.append("Intrinsics pixel center convention is not mapped.")
    except (KeyError, ValueError) as exc:
        intrinsics = None
        issues.append(f"Intrinsics unavailable: {exc}")
    _ = session.near_plane_cm  # fail closed if an enabled metric mapping is bad
    missing_poses = 0
    pose_qpc_missing, pose_qpc_regressions, prev_qpc = 0, 0, None
    qpc_mapped = bool(session.config["pose"].get("qpc_column"))
    comparison_origin = None
    compared_frames, relative_pts_disagreements = 0, 0
    max_relative_pts_difference = 0.0
    depth_index = names.index("depth")
    timing_csv.parent.mkdir(parents=True, exist_ok=True)
    with timing_csv.open("w", newline="", encoding="utf-8") as file:
        writer = csv.writer(file)
        writer.writerow(["frame_index", "nominal_seconds", "pose_available", "pose_qpc",
                         *[f"{name}_{suffix}" for name in names
                           for suffix in ("ordinal", "pts", "time_base", "pts_seconds")]])
        streams = [_scan(session.media[name], media[name], session.fps, depth=name == "depth") for name in names]
        for index, (*items, _) in enumerate(zip_longest(*streams, range(known_count or 0))):
            pose = session.get_camera_pose(index)
            if known_count is None or index < known_count:
                missing_poses += pose is None
            if qpc_mapped and pose is not None:
                if pose.qpc is None:
                    pose_qpc_missing += 1
                else:
                    pose_qpc_regressions += prev_qpc is not None and pose.qpc < prev_qpc
                    prev_qpc = pose.qpc
            row = [index, float(index / session.fps), int(pose is not None), pose.qpc if pose else None]
            for item in items:
                if item is None:
                    row.extend([None] * 4)
                else:
                    t = item[0]
                    row.extend([t.index, t.pts, t.time_base, t.pts_seconds])
            writer.writerow(row)
            a, b = items[names.index("rgb")], items[names.index("normal")]
            if a and b:
                ta, tb = a[0], b[0]
                if ta.pts is not None and tb.pts is not None and ta.time_base and tb.time_base:
                    offset = tb.pts * tb.time_base - ta.pts * ta.time_base
                    if comparison_origin is None:
                        comparison_origin = offset
                    difference = abs(offset - comparison_origin)
                    tolerance = min(ta.time_base + tb.time_base, Fraction(1, 2) / session.fps)
                    compared_frames += 1
                    relative_pts_disagreements += int(difference > tolerance)
                    max_relative_pts_difference = max(max_relative_pts_difference, float(difference))
            item = items[depth_index]
            if item is None:
                continue
            try:
                _, k = session.depth_parameters(index)
            except ValueError:
                stats["invalid_transform_rows"] += index in depths.rows
                continue
            stats["observed_k_min"] = k if stats["observed_k_min"] is None else min(stats["observed_k_min"], k)
            stats["observed_k_max"] = k if stats["observed_k_max"] is None else max(stats["observed_k_max"], k)
            if index % depth_step:
                continue
            try:
                depth = session.decode_depth_frame(item[1], k)
            except (av.FFmpegError, ValueError) as exc:
                issues.append(f"Depth pixel conversion failed at ordinal {index}: {exc}")
                continue
            vals = depth.relative[depth.valid]
            finite = vals[np.isfinite(vals)]
            stats["sampled_frames"] += 1
            stats["pixels"] += int(depth.valid.size)
            stats["masked_far_sky"] += int(depth.valid.size - vals.size)
            stats["all_invalid_frames"] += int(not vals.size)
            stats["nonfinite_declared_valid"] += int(vals.size - finite.size)
            if depth.metric_cm is not None:
                stats["nonfinite_declared_valid"] += int((~np.isfinite(depth.metric_cm[depth.valid])).sum())
            stats["finite_outside_relative_range"] += int(((finite < 0) | (finite > 1)).sum())
            if finite.size:
                low, high = float(finite.min()), float(finite.max())
                stats["relative_min"] = low if stats["relative_min"] is None else min(low, stats["relative_min"])
                stats["relative_max"] = high if stats["relative_max"] is None else max(high, stats["relative_max"])
    count = known_count if known_count is not None else media["rgb"].frames
    if known_count is None:
        limitations.append("Manifest frame count not mapped; decoded RGB count is the baseline.")
        # The CSV can extend beyond RGB for mismatched modalities; compare poses to
        # the RGB baseline only.
        missing_poses = sum(session.get_camera_pose(i) is None for i in range(count))
    if count == 0:
        issues.append("No frames to validate.")
    if intrinsics and media["depth"].decoded_shapes != {(intrinsics.width, intrinsics.height)}:
        issues.append("Depth raster does not match the mapped intrinsics.")
    if session.world is None:
        limitations.append("World metadata file is absent.")
    if any(not session.config["pose"].get(x)
           for x in ("position_unit", "euler_unit", "world_axes", "angle_convention")):
        limitations.append("Pose units/axis/angle conventions are not all mapped; no extrinsic matrix is produced.")
    if session.near_plane_cm is None:
        limitations.append("Only relative depth is enabled.")
    for name, stat in media.items():
        if stat.frames != count:
            issues.append(f"{name}: decoded {stat.frames}, expected {count}.")
        if len(stat.decoded_shapes) > 1:
            issues.append(f"{name}: raster changed within the session.")
        if stat.bad_depth_bit_depth:
            issues.append(f"{name}: expected 10-bit samples.")
        if stat.decode_error or stat.corrupt_frames:
            issues.append(f"{name}: decode error or frames flagged corrupt.")
        if stat.nonincreasing_pts or stat.pts_off_grid:
            issues.append(f"{name}: non-monotonic or off-grid PTS.")
        if stat.missing_pts:
            if name != "depth" or stat.missing_pts != stat.frames:
                issues.append(f"{name}: unexpected missing PTS.")
            else:
                limitations.append("Raw HEVC has no usable PTS; aligned by decoded ordinal only.")
    depth_counts, pose_counts = _row_counts(depths, count), _row_counts(poses, count)
    for label, result in (("Depth metadata", depth_counts), ("Pose table", pose_counts)):
        if any(result[k] for k in ("missing_or_ambiguous_ids", "duplicate_ids", "out_of_range_ids")):
            issues.append(f"{label}: missing, duplicate or out-of-range frame IDs.")
    if missing_poses:
        issues.append(f"Pose unavailable or non-finite on {missing_poses} expected frames.")
    if pose_qpc_missing or pose_qpc_regressions:
        issues.append("Mapped pose QPC is missing or regresses.")
    raw_camera = session.camera_sample_summary(count)
    if raw_camera and any(raw_camera[k] for k in ("qpc_regressions", "invalid_qpc_samples", "out_of_range_frame_ids")):
        issues.append("Raw camera samples have invalid QPC or out-of-range frame IDs.")
    if any(stats[k] for k in ("invalid_transform_rows", "nonfinite_declared_valid", "finite_outside_relative_range")):
        issues.append("Invalid depth transform or decoded values.")
    if stats["all_invalid_frames"]:
        issues.append("One or more sampled depth frames contain no valid pixels.")
    if not stats["sampled_frames"]:
        issues.append("No depth pixels were validated.")
    stats["masked_fraction"] = stats["masked_far_sky"] / stats["pixels"] if stats["pixels"] else None
    if relative_pts_disagreements:
        issues.append("RGB and normal PTS have different relative timing at shared ordinals.")
    if comparison_origin:
        limitations.append("RGB and normal first paired PTS differ; a container-origin difference alone "
                           "does not establish a content shift.")
    return {
        "session_path": str(session.root), "fps": str(session.fps), "expected_frames": count,
        "count_basis": "manifest" if known_count is not None else "decoded_rgb",
        "field_map_evidence": session.config["evidence"], "manifest_sync_status": session.manifest.get("sync_status"),
        "manifest_sync_report": session.manifest.get("sync_report"),
        "manifest_frame_accounting": session.manifest.get("frame_accounting"),
        "streams": {name: stat.result() for name, stat in media.items()},
        "rgb_normal_pts_comparison": {
            "paired_frames": compared_frames, "relative_pts_disagreements": relative_pts_disagreements,
            "max_relative_pts_difference_seconds": max_relative_pts_difference if compared_frames else None,
            "first_paired_normal_minus_rgb_pts_seconds": None if comparison_origin is None else float(comparison_origin),
        },
        "depth_meta": depth_counts, "depth_validation": stats, "pose_table": pose_counts,
        "pose_unavailable_frames": missing_poses, "raw_camera": raw_camera,
        "pose_qpc_missing": pose_qpc_missing if qpc_mapped else None,
        "pose_qpc_regressions": pose_qpc_regressions if qpc_mapped else None,
        "intrinsics": None if intrinsics is None else {
            "K": intrinsics.K.tolist(), "size_wh": [intrinsics.width, intrinsics.height],
            "pixel_convention": intrinsics.pixel_convention,
        },
        "timing_csv": str(timing_csv), "issues": issues, "limitations": limitations,
    }
