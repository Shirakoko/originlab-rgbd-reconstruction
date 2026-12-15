"""Bounded-window static RGB-D fusion in the single-frame pipeline's metric ENU world."""

import csv
import json
from collections import Counter
from dataclasses import asdict, dataclass
from pathlib import Path
from time import perf_counter

import numpy as np
import open3d as o3d

from src.dataset.schema import number
from src.reconstruction.dynamics import Dynamics, temporal_filter
from src.reconstruction.geometry import axes_matrix, sample_registered, transform_points, unproject
from src.reconstruction.session_cloud import metric_depth, sequence_transforms, verify_profile


@dataclass(frozen=True)
class Settings:
    min_depth: float = .1
    max_depth: float = 50.
    stride: int = 1
    voxel_m: float = .05
    sor_neighbors: int = 20
    sor_std: float = 2.
    offsets: tuple = (1, 4)
    abs_m: float = .035
    rel: float = .01
    min_views: int = 2

    def check(self):
        if (not np.isfinite([self.min_depth, self.max_depth, self.voxel_m, self.sor_std, self.abs_m, self.rel]).all()
                or not 0 <= self.min_depth < self.max_depth or min(self.voxel_m, self.sor_std) <= 0
                or min(self.abs_m, self.rel) < 0 or type(self.stride) != int or self.stride < 1
                or type(self.sor_neighbors) != int or self.sor_neighbors < 2 or not self.offsets
                or any(type(x) != int or x < 1 for x in self.offsets)
                or type(self.min_views) != int or self.min_views < 1):
            raise ValueError("Invalid depth interval, voxel/SOR, stride or temporal settings")


class VoxelMap:
    """Open3D trace provides the raw hit count for an exact weighted cross-batch merge."""
    def __init__(self, size, lower, upper, color, batch_points=250_000):
        self.size, self.lower, self.upper, self.color = size, lower, upper, color
        self.batch_points = batch_points
        self.points, self.colors, self.cells = [], [], {}
        self.pending = 0

    def add(self, pts, rgb):
        if len(pts):
            self.points.append(pts)
            if self.color:
                self.colors.append(rgb)
            self.pending += len(pts)
        if self.pending >= self.batch_points:
            self.flush()

    def flush(self):
        if not self.pending:
            return
        pts = np.concatenate(self.points)
        cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(pts))
        if self.color:
            cloud.colors = o3d.utility.Vector3dVector(np.concatenate(self.colors) / 255.)
        down, _, groups = cloud.voxel_down_sample_and_trace(self.size, self.lower, self.upper)
        n = len(groups)
        count = np.fromiter((len(g) for g in groups), np.int64, count=n)
        # Use a member, not the centroid, to recover Open3D's global cell key.
        first = np.fromiter((g[0] for g in groups), np.intp, count=n)
        keys = np.floor((pts[first] - self.lower) / self.size).astype(np.int64)
        channels = [np.asarray(down.points)]
        if self.color:
            channels.append(np.asarray(down.colors))
        sums = np.column_stack([np.column_stack(channels) * count[:, None], count])
        for key, val in zip(map(tuple, keys), sums):
            if key in self.cells:
                self.cells[key] += val
            else:
                self.cells[key] = val.copy()  # do not pin an entire old batch for one new cell
        self.points.clear()
        self.colors.clear()
        self.pending = 0

    def finish(self):
        self.flush()
        if len(self.cells) < 3:
            raise ValueError("Fewer than three occupied static voxels; cannot produce a filtered scene")
        values = np.array(list(self.cells.values()))
        self.cells.clear()
        mean = values[:, :-1] / values[:, -1:]
        out = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(mean[:, :3]))
        if self.color:
            out.colors = o3d.utility.Vector3dVector(mean[:, 3:])
        return out


def _voxel_bounds(poses, intr, center, opt):
    # A sphere containing every retained frustum around its camera. Snap to a
    # whole metre-grid voxel, independent of the first observed surface/batch.
    corners = np.array([[x + center, y + center, 1.] for x in (0, intr.width - 1) for y in (0, intr.height - 1)])
    radius = opt.max_depth * np.linalg.norm(corners @ np.linalg.inv(intr.K).T, axis=1).max()
    xyz = np.stack([t[:3, 3] for t in poses.values()])
    lower = (np.floor((xyz.min(0) - radius) / opt.voxel_m) - 1) * opt.voxel_m
    upper = (np.ceil((xyz.max(0) + radius) / opt.voxel_m) + 1) * opt.voxel_m
    return lower, upper


def save_csv(path, rows, fields=None):
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=fields or list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def save_json(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf-8")


def fuse(reader, start, stop, dest: Path, opt=Settings()):
    started = perf_counter()
    opt.check()
    if start < 0 or stop <= start or (reader.expected_frames is not None and stop > reader.expected_frames):
        raise ValueError(f"Range [{start}, {stop}) is empty or outside the session (count={reader.expected_frames})")
    if dest.exists() and any(dest.iterdir()):
        raise ValueError(f"Output not empty: {dest}; choose a new directory")
    spec = verify_profile(reader)
    intr, center = reader.get_camera_intrinsics(), number(spec["pixel_center_offset"])
    if not intr.pixel_convention or center not in (0, .5):
        raise ValueError("Need reviewed depth pixel-center convention")
    dynamics = Dynamics(reader)
    temporal = dynamics.source == "temporal"
    offsets = sorted(set(opt.offsets)) if temporal else []
    if temporal and not any(sum(start <= i+k < stop for d in offsets for k in (-d, d)) >= opt.min_views
                            for i in range(start, stop)):
        raise ValueError("Not enough reference frames in range for requested offsets/min-views")
    poses = sequence_transforms(reader, start, stop, spec, axes_matrix(spec["native_camera_axes_in_rdf"], spec["camera_handedness"]),
                                axes_matrix(spec["native_world_axes_in_enu"], spec["world_handedness"]))
    lower, upper = _voxel_bounds(poses, intr, center, opt)
    color = spec.get("rgb") is not None and reader.media["rgb"].path.is_file()
    voxels = VoxelMap(opt.voxel_m, lower, upper, color)
    cache, next_read = {}, start
    radius = min(max(offsets, default=0), stop - start - 1)
    frames, trajectory, tracks, counts = [], [], [], Counter()
    for i, t in poses.items():
        while next_read <= min(stop - 1, i + radius):
            _, z, ok = metric_depth(reader, next_read, intr)
            # Keep full-resolution axial Z for visibility, even when sampling candidates by stride.
            vis = np.where(ok & np.isfinite(z) & (z > 0) & (z >= opt.min_depth) & (z <= opt.max_depth), z, np.nan)
            cache[next_read] = (z, ok, vis)
            next_read += 1
        z, ok, _ = cache[i]
        p = unproject(z, ok, intr.K, center=center, z_min=opt.min_depth, z_max=opt.max_depth,
                      stride=opt.stride, allow_empty=True)
        world = transform_points(p.points, t)
        if not np.isfinite(world).all():
            raise ValueError(f"Nonfinite world points at frame {i}")
        seconds = float(i / reader.fps)
        if temporal:
            refs = [(poses[j], cache[j][2]) for k in offsets for j in (i-k, i+k) if start <= j < stop]
            keep, reasons = temporal_filter(world, refs, intr.K, center, opt.abs_m, opt.rel, opt.min_views)
        else:
            keep, reasons, objects = dynamics.annotated_filter(i, seconds, p, world, z.shape)
            tracks.extend(objects)
        rgb = None
        if color:
            image = reader.get_rgb(i)
            if reader.media["rgb"].get(i)[0].corrupt:
                raise ValueError(f"RGB frame {i} was flagged corrupt")
            rgb = sample_registered(image, p, z.shape, spec["rgb"]["registration"])[keep]
        voxels.add(world[keep], rgb)
        stats = {**p.stats, **reasons, "static_input": int(keep.sum())}
        counts.update(stats)
        frames.append({"frame": i, **stats})
        trajectory.append(dict(frame=i, nominal_seconds=seconds, east_m=t[0, 3], north_m=t[1, 3], up_m=t[2, 3],
                               **{f"t{r}{c}": t[r, c] for r in range(4) for c in range(4)}))
        cache.pop(i - radius, None)
    cloud = voxels.finish()
    n = len(cloud.points)
    neighbors = min(opt.sor_neighbors, n - 1)
    cloud, _ = cloud.remove_statistical_outlier(nb_neighbors=neighbors, std_ratio=opt.sor_std)
    if not len(cloud.points):
        raise ValueError("Global SOR removed all points; no scene written")
    lo, hi = cloud.get_min_bound(), cloud.get_max_bound()
    dest.mkdir(parents=True, exist_ok=True)
    if not o3d.io.write_point_cloud(str(dest / "static.ply"), cloud, write_ascii=False):
        raise OSError("Open3D failed to write static.ply")
    save_csv(dest / "trajectory.csv", trajectory)
    save_csv(dest / "frames.csv", frames)
    if not temporal:
        save_csv(dest / "objects.csv", tracks, ["frame", "nominal_seconds", "object_id", "position_kind",
                                                "east_m", "north_m", "up_m", "sampled_points"])
    report = dict(session=str(reader.root.resolve()), synthetic=reader.manifest.get("synthetic") is True,
                  frame_range_half_open=[start, stop], frames=len(frames), fps=str(reader.fps),
                  world="local ENU metres", pose="T_world_camera; RDF to ENU, column vectors, CSV row-major t00..t33",
                  profile_evidence=spec["evidence"], depth_K=intr.K.tolist(), pixel_center_offset=center,
                  dynamics=dynamics.spec, settings=asdict(opt), open3d=o3d.__version__, rgb_registered=color,
                  counts={**counts, "occupied_voxels": n, "sor_removed": n - len(cloud.points),
                          "final_points": len(cloud.points)}, sor_neighbors_used=neighbors,
                  aabb_m=dict(min=lo.tolist(), max=hi.tolist(), extent=(hi-lo).tolist()),
                  elapsed_s=perf_counter() - started,
                  timing_scope="per run: profile/pose lookup through decode, fusion, SOR, PLY and CSV writes; excludes imports, reader init and report",
                  limitations=("Visibility consistency, not instance segmentation. Occluded/unseen points have no vote; "
                               "unsupported points discarded. Slow, coplanar or repeated motion may survive. No inferred tracks."
                               if temporal else "Tracks use observed mask surface centroids or annotated box centers, not inferred poses."))
    save_json(dest / "report.json", report)
    return report
