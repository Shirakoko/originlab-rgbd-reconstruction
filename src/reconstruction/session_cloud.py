"""Connect a single decoded session frame to a reviewed reconstruction profile."""

import hashlib
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import pyarrow.dataset as ds

from src.dataset.schema import UniqueFrameRows, number
from src.dataset.session import CONTRACT, FRAME_TABLE, SESSION, WORLD, SessionReader
from src.reconstruction.geometry import (
    axes_matrix, map_normals, sample_registered, transform_points, unproject, world_from_camera,
)


def verify_profile(reader):
    spec = reader.config.get("reconstruction")
    if not isinstance(spec, dict) or not str(spec.get("evidence") or "").strip():
        raise ValueError("Missing reviewed reconstruction profile/evidence; inspect the session with the probe command")
    if "fixture_id" in spec:
        if (not reader.config.get("synthetic_fixture") or reader.manifest.get("synthetic") is not True
                or reader.manifest.get("fixture_id") != spec["fixture_id"]):
            raise ValueError("Calibration fixture profile does not match this session")
    else:
        for path in (SESSION, CONTRACT, WORLD):
            expected = spec.get("binding_sha256", {}).get(path)
            if not isinstance(expected, str) or hashlib.sha256((reader.root / path).read_bytes()).hexdigest() != expected:
                raise ValueError(f"Missing or mismatched reviewed SHA-256 for {path}; recheck this session")
    if spec["depth_kind"] != "planar_z" or spec["depth_input"] != "metric_cm" or reader.near_plane_cm is None:
        raise ValueError("World export requires verified metric planar Z. Relative depth is not a metre scale.")
    if spec["projection"] != "rectified_depth_pinhole":
        raise ValueError("Only verified rectified pinhole depth is supported")
    return spec


def read_transform(reader, index, spec, cb, wb, matrix_rows=None):
    pose = spec["pose"]
    if pose["representation"] == "matrix":
        frame_col, matrix_col = pose["frame_column"], pose["matrix_column"]
        if matrix_rows is None:
            rows = ds.dataset(reader.root / FRAME_TABLE, format="parquet").to_table(
                columns=[matrix_col], filter=ds.field(frame_col) == index)
            values = rows[0][0].as_py() if len(rows) == 1 else None
        else:
            values = matrix_rows.get(index, {}).get(matrix_col)
        if values is None:
            raise ValueError(f"No unique matrix pose for frame {index}")
    elif pose["representation"] == "euler_translation":
        camera = reader.get_camera_pose(index)
        if camera is None:
            raise ValueError(f"No valid camera pose for frame {index}; no interpolation")
        if list(camera.euler_fields) != pose["angle_columns_in_product_order"]:
            raise ValueError("Euler fields do not match declared rotation product")
        values = camera.position, camera.euler
    else:
        raise ValueError("Unknown pose representation")
    return world_from_camera(values, pose, cb, wb)


def sequence_transforms(reader, start, stop, spec, cb, wb):
    """Read just the requested matrix rows, once; duplicate/missing joins fail closed."""
    pose = spec["pose"]
    rows = None
    if pose["representation"] == "matrix":
        col = pose["frame_column"]
        table = ds.dataset(reader.root / FRAME_TABLE, format="parquet").to_table(
            columns=[col, pose["matrix_column"]], filter=(ds.field(col) >= start) & (ds.field(col) < stop))
        rows = UniqueFrameRows.build(table.to_pylist(), lambda row: row[col]).rows
    return {i: read_transform(reader, i, spec, cb, wb, rows) for i in range(start, stop)}


def metric_depth(reader, index, intr):
    depth = reader.get_depth(index)
    if reader.media["depth"].get(index)[0].corrupt:
        raise ValueError(f"depth frame {index} was flagged corrupt")
    if depth.metric_cm is None or depth.metric_cm.shape != (intr.height, intr.width):
        raise ValueError("Missing metric depth or depth raster disagrees with K")
    return depth, depth.metric_cm * 0.01, depth.valid & (depth.luma != 65535)


@dataclass
class CloudFrame:
    camera: np.ndarray
    world: np.ndarray
    colors: np.ndarray | None
    normal_camera: np.ndarray | None
    normal_world: np.ndarray | None
    rgb: np.ndarray | None
    z: np.ndarray
    transform: np.ndarray
    report: dict


def reconstruct(reader: SessionReader, index: int, *, z_min=0., z_max=None, stride=1):
    if index < 0 or (reader.expected_frames is not None and index >= reader.expected_frames):
        raise ValueError(f"Frame {index} is outside the declared session range")
    spec = verify_profile(reader)
    cb = axes_matrix(spec["native_camera_axes_in_rdf"], spec["camera_handedness"])
    wb = axes_matrix(spec["native_world_axes_in_enu"], spec["world_handedness"])
    T = read_transform(reader, index, spec, cb, wb)
    intr = reader.get_camera_intrinsics()
    if not intr.pixel_convention:
        raise ValueError("Missing depth pixel-center evidence")
    depth, z, ok = metric_depth(reader, index, intr)
    center = number(spec["pixel_center_offset"])
    cloud = unproject(z, ok, intr.K, center=center, z_min=z_min, z_max=z_max, stride=stride)
    camera = cloud.points
    world = transform_points(camera, T)
    if not np.isfinite(world).all():
        raise ValueError("Nonfinite world coordinates")
    rgb = reader.get_rgb(index) if reader.media["rgb"].path.is_file() else None
    color_spec, normal_spec = spec.get("rgb"), spec.get("normals")
    colors = normal_c = normal_w = None
    color_status, normal_status = "registration not verified", "encoding or registration not verified"
    if rgb is None:
        color_status = "no RGB stream"
    elif color_spec is not None:
        colors = sample_registered(rgb, cloud, z.shape, color_spec["registration"])
        color_status = "RGB24 mapped"
    if normal_spec is not None:
        if reader.media["normal"].path.is_file():
            codes = sample_registered(reader.get_normal(index), cloud, z.shape, normal_spec["registration"])
            normal_c, normal_w, invalid = map_normals(codes, normal_spec, T, cb, wb)
            normal_status = f"omitted: {invalid} invalid vectors on retained points" if invalid else "mapped"
        else:
            normal_status = "no normal stream"
    for key, used in (("rgb", rgb is not None), ("normal", normal_spec is not None)):
        if used and reader.media[key].path.is_file() and reader.media[key].get(index)[0].corrupt:
            raise ValueError(f"{key} frame {index} was flagged corrupt")
    uvw = camera @ intr.K.T
    projected = uvw[:, :2] / uvw[:, 2:3]
    reproj = np.abs(projected - (np.column_stack((cloud.u, cloud.v)) + center)).max()
    report = {
        "session": str(reader.root.resolve()), "frame": index, "synthetic": reader.manifest.get("synthetic") is True,
        "nominal_seconds": float(index / reader.fps), "profile": spec, "schema_evidence": reader.config["evidence"],
        "unit": "metre", "camera_axes": "right, down, forward (RDF; right-handed)",
        "world_axes": "east, north, up (ENU; right-handed; local, not georeferenced)",
        "T_world_camera_column_vectors_row_major": T.tolist(), "rotation_determinant": float(np.linalg.det(T[:3, :3])),
        "depth_K": intr.K.tolist(), "depth_size_wh": [intr.width, intr.height],
        "log_K": depth.k, "near_plane_cm": depth.near_plane_cm, "pixel_center_offset": center,
        "z_filter_m_inclusive": [z_min, z_max], "stride": stride, "counts": cloud.stats,
        "retained_z_range_m": [float(camera[:, 2].min()), float(camera[:, 2].max())],
        "max_reprojection_error_px": float(reproj),
        "max_transform_roundtrip_error_m": float(np.abs(transform_points(world, np.linalg.inv(T)) - camera).max()),
        "rgb": color_status, "normals": normal_status,
    }
    return CloudFrame(camera, world, colors, normal_c, normal_w, rgb, np.where(ok, z, np.nan), T, report)
