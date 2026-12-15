"""Shared, bounded-window stream of reviewed static samples for point and TSDF fusion."""

from dataclasses import dataclass

import numpy as np

from src.dataset.schema import number
from src.reconstruction.dynamics import Dynamics, temporal_filter
from src.reconstruction.geometry import axes_matrix, sample_registered, transform_points, unproject
from src.reconstruction.session_cloud import metric_depth, sequence_transforms, verify_profile


def check_selection(opt):
    if (not np.isfinite([opt.min_depth, opt.max_depth, opt.abs_m, opt.rel]).all()
            or not 0 <= opt.min_depth < opt.max_depth or min(opt.abs_m, opt.rel) < 0
            or type(opt.stride) is not int or opt.stride < 1 or not opt.offsets
            or any(type(x) != int or x < 1 for x in opt.offsets)
            or type(opt.min_views) != int or opt.min_views < 1):
        raise ValueError("Invalid depth interval, stride or temporal settings")


@dataclass
class StaticFrame:
    index: int
    pose: np.ndarray  # RDF camera -> ENU world, metres
    world: np.ndarray
    u: np.ndarray
    v: np.ndarray
    z: np.ndarray  # retained axial samples in metres, NOT ranges along unit rays
    rgb: np.ndarray | None
    stats: dict
    tracks: list
    observation: tuple | None = None  # native RGB, axial Z raster, validity for selected previews


class StaticSequence:
    def __init__(self, reader, start, stop, opt, *, preview_ids=()):
        if start < 0 or stop <= start or (reader.expected_frames is not None and stop > reader.expected_frames):
            raise ValueError(f"Range [{start}, {stop}) is empty or outside the session (count={reader.expected_frames})")
        self.reader, self.opt = reader, opt
        self.start, self.stop = start, stop
        self.preview_ids = frozenset(preview_ids)
        spec = self.spec = verify_profile(reader)
        self.intr, self.center = reader.get_camera_intrinsics(), number(spec["pixel_center_offset"])
        if not self.intr.pixel_convention or self.center not in (0, .5):
            raise ValueError("Need reviewed depth pixel-center convention")
        self.dynamics = Dynamics(reader)
        self.temporal = self.dynamics.source == "temporal"
        self.offsets = sorted(set(opt.offsets)) if self.temporal else []
        if self.temporal and not any(sum(start <= i+k < stop for d in self.offsets for k in (-d, d)) >= opt.min_views
                                     for i in range(start, stop)):
            raise ValueError("Not enough reference frames in range for requested offsets/min-views")
        self.poses = sequence_transforms(reader, start, stop, spec,
                                        axes_matrix(spec["native_camera_axes_in_rdf"], spec["camera_handedness"]),
                                        axes_matrix(spec["native_world_axes_in_enu"], spec["world_handedness"]))
        self.has_rgb = reader.media["rgb"].path.is_file()
        self.color = spec.get("rgb") is not None and self.has_rgb

    def __iter__(self):
        r, opt, intr = self.reader, self.opt, self.intr
        cache, next_read = {}, self.start
        radius = min(max(self.offsets, default=0), self.stop - self.start - 1)
        for i, t in self.poses.items():
            while next_read <= min(self.stop - 1, i + radius):
                _, z, ok = metric_depth(r, next_read, intr)
                vis = (np.where(ok & np.isfinite(z) & (z > 0) & (z >= opt.min_depth) & (z <= opt.max_depth), z, np.nan)
                       if self.temporal else None)
                cache[next_read] = z, ok, vis
                next_read += 1
            z, ok, _ = cache[i]
            p = unproject(z, ok, intr.K, center=self.center, z_min=opt.min_depth, z_max=opt.max_depth,
                          stride=opt.stride, allow_empty=True)
            world = transform_points(p.points, t)
            if not np.isfinite(world).all():
                raise ValueError(f"Nonfinite world points at frame {i}")
            tracks = []
            if self.temporal:
                refs = [(self.poses[j], cache[j][2]) for k in self.offsets for j in (i-k, i+k)
                        if self.start <= j < self.stop]
                keep, reasons = temporal_filter(world, refs, intr.K, self.center, opt.abs_m, opt.rel, opt.min_views)
            else:
                keep, reasons, tracks = self.dynamics.annotated_filter(i, float(i / r.fps), p, world, z.shape)
            image = rgb = observation = None
            if self.color or (self.has_rgb and i in self.preview_ids):
                image = r.get_rgb(i)
                if r.media["rgb"].get(i)[0].corrupt:
                    raise ValueError(f"RGB frame {i} was flagged corrupt")
            if self.color:
                rgb = sample_registered(image, p, z.shape, self.spec["rgb"]["registration"])[keep]
            if i in self.preview_ids:
                observation = image, z, ok
            u, v = p.u[keep], p.v[keep]
            yield StaticFrame(i, t, world[keep], u, v, z[v, u], rgb,
                              {**p.stats, **reasons, "static_input": len(u)}, tracks, observation)
            cache.pop(i - radius, None)
