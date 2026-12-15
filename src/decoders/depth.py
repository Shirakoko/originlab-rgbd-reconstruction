"""Inverse of the public v0.4.0 README log-depth formula."""

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class DepthFrame:
    luma: np.ndarray
    relative: np.ndarray
    valid: np.ndarray
    k: float
    metric_cm: np.ndarray | None
    near_plane_cm: float | None


def decode_depth(luma: np.ndarray, k: float, near_plane_cm: float | None = None) -> DepthFrame:
    if luma.dtype != np.uint16 or luma.ndim != 2:
        raise ValueError("Expected one gray16le plane as a 2-D uint16 array")
    if not np.isfinite(k) or k <= 0:
        raise ValueError("Depth K must be positive and finite")
    q = luma.astype(np.float64) / 65535.0
    valid = luma != 65535
    relative = (np.expm1(q * np.log1p(k)) / k).astype(np.float32)
    relative[~valid] = np.nan
    metric = None
    if near_plane_cm is not None:
        if not np.isfinite(near_plane_cm) or near_plane_cm <= 0:
            raise ValueError("Metric near plane must be positive and finite")
        metric = relative.astype(np.float64) * near_plane_cm
    return DepthFrame(luma, relative, valid, k, metric, near_plane_cm)
