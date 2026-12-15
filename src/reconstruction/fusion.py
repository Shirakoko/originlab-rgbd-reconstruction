"""Voxel-weighted static point-cloud accumulation in metric ENU."""

import numpy as np
import open3d as o3d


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


def voxel_map(seq, opt):
    # A sphere containing every retained frustum around its camera. Snap to a
    # whole metre-grid voxel, independent of the first observed surface/batch.
    intr, center = seq.intr, seq.center
    corners = np.array([[x + center, y + center, 1.] for x in (0, intr.width - 1) for y in (0, intr.height - 1)])
    radius = opt.max_depth * np.linalg.norm(corners @ np.linalg.inv(intr.K).T, axis=1).max()
    xyz = np.stack([t[:3, 3] for t in seq.poses.values()])
    lower = (np.floor((xyz.min(0) - radius) / opt.voxel_m) - 1) * opt.voxel_m
    upper = (np.ceil((xyz.max(0) + radius) / opt.voxel_m) + 1) * opt.voxel_m
    return VoxelMap(opt.voxel_m, lower, upper, seq.color)


def finish_cloud(voxels, opt):
    cloud = voxels.finish()
    n = len(cloud.points)
    neighbors = min(opt.sor_neighbors, n - 1)
    cloud, _ = cloud.remove_statistical_outlier(nb_neighbors=neighbors, std_ratio=opt.sor_std)
    if not len(cloud.points):
        raise ValueError("Global SOR removed all points; no scene written")
    return cloud, dict(occupied_voxels=n, sor_removed=n-len(cloud.points), sor_neighbors_used=neighbors)
