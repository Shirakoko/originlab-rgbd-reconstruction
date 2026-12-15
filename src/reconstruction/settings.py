"""Shared point-cloud and TSDF reconstruction parameters."""

from dataclasses import dataclass

import numpy as np

from src.reconstruction.static_frames import check_selection


@dataclass(frozen=True)
class ReconstructionSettings:
    voxel_m: float = .04
    sdf_trunc_m: float = .12
    min_depth: float = .1
    max_depth: float = 8.
    offsets: tuple = (1, 4)
    abs_m: float = .035
    rel: float = .01
    min_views: int = 2
    min_component_triangles: int = 12
    target_triangles: int = 20000  # 0 disables decimation
    sor_neighbors: int = 20
    sor_std: float = 2.
    stride = 1  # TSDF uses the calibrated raster, so both algorithms admit the same pixels

    def check(self):
        check_selection(self)
        if (not np.isfinite([self.voxel_m, self.sdf_trunc_m]).all() or self.voxel_m <= 0
                or not self.voxel_m <= self.sdf_trunc_m <= 16 * self.voxel_m):
            raise ValueError("Require positive voxel length and a TSDF truncation band of 1 to 16 voxels")
        if (type(self.min_component_triangles) != int or self.min_component_triangles < 0
                or type(self.target_triangles) != int or self.target_triangles < 0):
            raise ValueError("Mesh triangle thresholds must be nonnegative integers")
        if (not np.isfinite(self.sor_std) or self.sor_std <= 0
                or type(self.sor_neighbors) != int or self.sor_neighbors < 2):
            raise ValueError("Invalid point-cloud SOR settings")
