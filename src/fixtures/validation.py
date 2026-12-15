"""Measure saved fusion artifacts against the synthetic renderer (never input to fusion)."""

import csv
import json
from pathlib import Path

import numpy as np
import open3d as o3d

from src.fixtures.sequence import FIXTURE, STATIC, actor, camera


def evaluate(run):
    report = json.loads((run / "report.json").read_text(encoding="utf-8"))
    manifest = json.loads((Path(report["session"]) / "session.json").read_text(encoding="utf-8"))
    if manifest.get("fixture_id") != FIXTURE or not report["synthetic"]:
        raise ValueError("These ground-truth checks are ONLY for the continuous fixture")
    cloud = o3d.io.read_point_cloud(str(run / "static.ply"))
    p = np.asarray(cloud.points)
    if not len(p) or len(p) != report["counts"]["final_points"] or not np.isfinite(p).all():
        raise ValueError("Invalid saved PLY or reported point count")
    if not np.allclose([p.min(0), p.max(0)], [report["aabb_m"]["min"], report["aabb_m"]["max"]]):
        raise ValueError("Saved point-cloud bounds differ from the reported bounds")
    distances = np.stack([np.linalg.norm(p - np.clip(p, lo, hi), axis=1) for lo, hi in STATIC], axis=1)
    idx, d = distances.argmin(1), distances.min(1)
    footprint = []
    for j, (lo, hi) in enumerate(STATIC):
        axes = np.array(lo) != hi
        on = p[(idx == j) & (d <= .08)][:, axes]
        footprint.append(len(np.unique(np.floor(on / .1).astype(int), axis=0)))
    with (run / "trajectory.csv").open(encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    start, stop = report["frame_range_half_open"]
    if [int(row["frame"]) for row in rows] != list(range(start, stop)):
        raise ValueError("Incomplete or unordered saved camera trajectory")
    measured = np.array([[[float(row[f"t{j}{k}"]) for k in range(4)] for j in range(4)] for row in rows])
    truth = np.stack([camera(i)[0] for i in range(start, stop)])
    r_err = measured[:, :3, :3] @ truth[:, :3, :3].transpose(0, 2, 1)
    angles = np.rad2deg(np.arccos(np.clip((r_err.trace(axis1=1, axis2=2) - 1) / 2, -1, 1)))
    pos_error = np.linalg.norm(measured[:, :3, 3] - truth[:, :3, 3], axis=1)
    residuals = {}
    if report["dynamics"]["source"] == "instance_masks":
        with (run / "objects.csv").open(encoding="utf-8") as f:
            objects = list(csv.DictReader(f))
        if [(int(r["frame"]), int(r["object_id"])) for r in objects] != [(i, 5) for i in range(start, stop)]:
            raise ValueError("Missing/incorrect moving actor track")
        errors = []
        for row in objects:
            lo, hi = actor(int(row["frame"]))
            position = np.array([float(row[k]) for k in ("east_m", "north_m", "up_m")])
            errors.append(np.linalg.norm(position - (np.array(lo) + hi) / 2))
        residuals["visible_centroid_vs_actor_center_max_m"] = float(max(errors))
    if cloud.has_colors():
        # The renderer's saturated magenta is unique to the actor; a fixture-only diagnostic.
        r, g, b = np.asarray(cloud.colors).T
        residuals["actor_colored_vertices"] = int(((r > .65) & (b - g > .09)).sum())
    return dict(frames=stop-start, mode=report["dynamics"]["source"],
                max_camera_center_error_m=float(pos_error.max()), max_camera_angle_error_deg=float(angles.max()),
                p95_to_static_surface_m=float(np.quantile(d, .95)), p99_to_static_surface_m=float(np.quantile(d, .99)),
                max_to_static_surface_m=float(d.max()), vertices_over_8cm=int((d > .08).sum()),
                fraction_over_8cm=float((d > .08).mean()),
                static_surface_cells_10cm=footprint, observed_surface_area_proxy_m2=round(sum(footprint) * .01, 2),
                **residuals)


def evaluate_comparison(root):
    runs = sorted(root.glob("frames_*/report.json"))
    if not runs:
        raise ValueError(f"No completed comparison runs in {root}")
    return [evaluate(r.parent) for r in runs]
